#include "mppi_unicycle/core.hpp"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>

namespace mppi_unicycle
{
namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double no_path = std::numeric_limits<double>::infinity();
// Limits of the prediction of the rollout start, in seconds: the replay of the wheel speeds
// before the pose time, the age of a pose, and the step of the pose between them.
constexpr double max_settling_time = 10.0;
constexpr double max_pose_age = 2.0;
constexpr double pose_step = 0.02;

// A detour is searched with D* Lite on a lattice along the route: a column of nodes for each
// sample of the route, and in a column a node for each offset to the side.
constexpr double detour_spacing = 0.10;  // m between the samples along the route
constexpr double detour_step = 0.05;  // m between the offsets a sample can take
// A way leads on to the next sample at the same offset or one step aside, which gives ramps
// of 1 in 2. A step sideways at a sample counts as this many times its length. The robot
// stops and turns in place before and after it, so it is taken only where no ramp leads on.
// At a few times its length, single steps sideways came up on ways that ramps could follow,
// and each of them stopped the robot.
constexpr double detour_sideways_cost = 20.0;
// The robot drives a step to the next sample heading along the route, and a step sideways
// turned a quarter to that side. A node is looked up in the costmap with each of the three.
constexpr std::array<double, 3> detour_yaws{0.0, 0.5 * pi, -0.5 * pi};
// A way costs its length times the weight of each node it enters. The weight is 1, and
constexpr double detour_offset_cost = 10.0;  // for each metre of offset from the route,
constexpr double detour_keep_cost = 8.0;  // for each metre away from the detour of the last solve,
constexpr double detour_collision_cost = 31.0;  // and for a collision cost of one half.
// Within the margin of an obstacle, where a way may lead for a robot that stands in one: this
// at its edge and twice this next to the obstacle, above every node outside of a margin.
constexpr double detour_margin_cost = 2000.0;
// Length of the lattice in detour ranges. Behind the examined range its nodes count as free
// until the robot gets there, and a new lattice is laid when the range reaches its end.
constexpr double detour_lattice_ranges = 4.0;
constexpr int no_offset = INT_MIN;
// Steps of the prediction that a turn in place is examined ahead in the costmap.
constexpr int turn_lookahead_steps = 3;
// Share of the deceleration limit of the wheels that a turn in place plans to slow down with.
constexpr double turn_braking_share = 0.8;
// Share of a margin by which a robot within it may lie deeper than it has been. It covers the
// scatter of localization and of a costmap of cells, and the few millimetres by which a point
// of the body beside the base frame moves in a turn in place.
constexpr double margin_tolerance = 0.15;
// Solves in a row outside of every margin after which a margin counts as left, and the depth
// that stands for its edge until then.
constexpr int margin_release_solves = 20;
constexpr double least_margin = 1e-6;

double square(double value)
{
  return value * value;
}

// Collision cost of the poses along a way of the robot, infinite where it must not go.
class Clearance
{
public:
  // The limit is the deepest that the robot may lie in the margin of an obstacle, zero for a
  // robot outside of every margin. The depth is the one at the start of the way.
  Clearance(double limit, double depth)
  : limit_(limit), depth_(depth)
  {
  }

  double cost(const MapCost & map)
  {
    if (!(map.margin > 0.0)) {
      depth_ = 0.0;
      return map.collision;
    }
    // A margin is not entered, and within one the robot comes no closer to the obstacle than
    // its limit. From deeper than that, where an obstacle came up to the robot, the way leads
    // out: every pose lies less deep than the one before.
    if (map.margin > limit_ && map.margin > depth_) {
      return no_path;
    }
    depth_ = std::min(depth_, map.margin);
    // A cell of a margin costs more than any cell outside of one, so the way out is taken.
    return 1.0 + map.margin;
  }

private:
  double limit_, depth_;
};

bool finite(const Pose & pose)
{
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

std::uint64_t mix(std::uint64_t value)
{
  value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
  value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
  return value ^ (value >> 31);
}

// SplitMix64. Its state is one integer, so every sample can run its own stream. The noise is
// then drawn in parallel and does not depend on the number of threads.
struct SampleRandom
{
  using result_type = std::uint64_t;
  static constexpr result_type min() {return 0;}
  static constexpr result_type max() {return std::numeric_limits<result_type>::max();}
  result_type operator()() {return mix(state += 0x9e3779b97f4a7c15ULL);}
  result_type state;
};
}  // namespace

double wrap(double angle)
{
  return std::remainder(angle, 2.0 * pi);
}

double distance(const Pose & a, const Pose & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

Pose advance(const Pose & pose, const VOmega & input, double dt)
{
  return {
    pose.x + dt * input.v * std::cos(pose.yaw),
    pose.y + dt * input.v * std::sin(pose.yaw),
    wrap(pose.yaw + dt * input.omega),
  };
}

namespace
{
// Moves the pose with the heading it has halfway through the turn. The mean velocity of a wheel
// response over the step places the pose closer than the heading at the start of the step does.
Pose advance_midway(const Pose & pose, const VOmega & mean, double dt)
{
  const double turn = dt * mean.omega;
  return {
    pose.x + dt * mean.v * std::cos(pose.yaw + 0.5 * turn),
    pose.y + dt * mean.v * std::sin(pose.yaw + 0.5 * turn),
    wrap(pose.yaw + turn),
  };
}

// Moves one wheel toward a constant target for dt and returns its mean speed over that time.
// The reference ramps to the target and rests there: at the acceleration limit while the wheel
// speeds up and at the deceleration limit while it slows down. A wheel that changes direction
// slows down to rest first. The speed follows the reference with the time constant. Every phase
// has a closed solution, so the result does not depend on how a time span is divided into steps.
double drive_wheel(
  double & reference, double & speed, double target, double dt, double time_constant,
  double accel_limit, double decel_limit)
{
  if (!(dt > 0.0)) {
    return speed;
  }
  double travelled = 0.0;
  double rest = dt;
  const std::array<double, 2> goals{reference * target < 0.0 ? 0.0 : target, target};
  for (const double goal : goals) {
    const double gap = goal - reference;
    const double limit = std::abs(goal) < std::abs(reference) ? decel_limit : accel_limit;
    if (gap == 0.0 || !(rest > 0.0)) {
      continue;
    }
    if (!(limit > 0.0)) {
      reference = goal;  // Without a limit the reference follows at once.
      continue;
    }
    const double needed = std::abs(gap) / limit;
    const double ramp = std::min(rest, needed);
    const double slope = std::copysign(limit, gap);
    const double reached = needed <= rest ? goal : reference + slope * ramp;
    if (time_constant > 0.0) {
      // Behind a ramping reference the speed settles at the reference minus slope * tau.
      const double decay = std::exp(-ramp / time_constant);
      const double offset = speed - reference + slope * time_constant;
      travelled += (reference - slope * time_constant) * ramp + 0.5 * slope * ramp * ramp +
        offset * time_constant * (1.0 - decay);
      speed = reference + slope * ramp - slope * time_constant + offset * decay;
    } else {
      travelled += (reference + 0.5 * slope * ramp) * ramp;
      speed = reached;
    }
    reference = reached;
    rest -= ramp;
  }
  if (rest > 0.0) {
    reference = target;
    if (time_constant > 0.0) {
      const double decay = std::exp(-rest / time_constant);
      const double offset = speed - target;
      travelled += target * rest + offset * time_constant * (1.0 - decay);
      speed = target + offset * decay;
    } else {
      travelled += target * rest;
      speed = target;
    }
  }
  return travelled / dt;
}
}  // namespace

std::vector<double> savitzky_golay_coefficients(int half_window, int order)
{
  if (half_window < 1 || order < 0 || order > 2 * half_window) {
    throw std::invalid_argument(
            "The Savitzky-Golay filter needs a half window of at least one sample and a "
            "polynomial order of at most twice the half window");
  }
  const int terms = order + 1;
  const int window = 2 * half_window + 1;
  // Sample positions scaled to [-1, 1] keep the normal equations well conditioned.
  std::vector<double> positions(window);
  for (int i = 0; i < window; ++i) {
    positions[i] = static_cast<double>(i - half_window) / half_window;
  }

  // Solve (X^T X) z = e_0 for the Vandermonde matrix X of the positions. The weights are X z.
  std::vector<double> matrix(terms * terms, 0.0);
  std::vector<double> z(terms, 0.0);
  z[0] = 1.0;
  std::vector<double> powers(2 * terms - 1);
  for (const double position : positions) {
    powers[0] = 1.0;
    for (std::size_t i = 1; i < powers.size(); ++i) {
      powers[i] = powers[i - 1] * position;
    }
    for (int row = 0; row < terms; ++row) {
      for (int column = 0; column < terms; ++column) {
        matrix[row * terms + column] += powers[row + column];
      }
    }
  }
  for (int column = 0; column < terms; ++column) {
    int pivot = column;
    for (int row = column + 1; row < terms; ++row) {
      if (std::abs(matrix[row * terms + column]) > std::abs(matrix[pivot * terms + column])) {
        pivot = row;
      }
    }
    std::swap_ranges(
      matrix.begin() + pivot * terms, matrix.begin() + (pivot + 1) * terms,
      matrix.begin() + column * terms);
    std::swap(z[pivot], z[column]);
    for (int row = column + 1; row < terms; ++row) {
      const double factor = matrix[row * terms + column] / matrix[column * terms + column];
      for (int i = column; i < terms; ++i) {
        matrix[row * terms + i] -= factor * matrix[column * terms + i];
      }
      z[row] -= factor * z[column];
    }
  }
  for (int row = terms - 1; row >= 0; --row) {
    for (int i = row + 1; i < terms; ++i) {
      z[row] -= matrix[row * terms + i] * z[i];
    }
    z[row] /= matrix[row * terms + row];
  }

  std::vector<double> weights(window);
  for (int i = 0; i < window; ++i) {
    for (int term = terms - 1; term >= 0; --term) {
      weights[i] = weights[i] * positions[i] + z[term];
    }
  }
  return weights;
}

MppiCore::MppiCore(Settings settings)
: settings_(settings),
  detour_search_(
    detour_spacing, std::hypot(detour_spacing, detour_step), detour_sideways_cost * detour_step)
{
  const std::array positive{
    settings.prediction_step, settings.sigma[0], settings.sigma[1], settings.lambda,
    settings.max_linear_speed, settings.max_angular_speed, settings.reference_speed,
    settings.track_width, settings.xy_goal_tolerance, settings.yaw_goal_tolerance,
  };
  const std::array nonnegative{
    settings.velocity_weight, settings.heading_weight, settings.distance_weight,
    settings.collision_weight, settings.terminal_weight, settings.control_change_weight[0],
    settings.control_change_weight[1], settings.wheel_speed_limit, settings.wheel_speed_floor,
    settings.actuator_dead_time, settings.actuator_time_constant, settings.wheel_accel_limit,
    settings.wheel_decel_limit, settings.detour_range, settings.detour_max_offset,
  };
  if (settings.samples < 3 || settings.prediction_steps < 2 ||
    !std::all_of(positive.begin(), positive.end(),
      [](double value) {return std::isfinite(value) && value > 0.0;}) ||
    !std::all_of(nonnegative.begin(), nonnegative.end(),
      [](double value) {return std::isfinite(value) && value >= 0.0;}) ||
    !(settings.exploration >= 0.0 && settings.exploration <= 1.0) ||
    !(settings.alpha >= 0.0 && settings.alpha <= 1.0))
  {
    throw std::invalid_argument("Invalid MPPI horizon, noise, limits, cost weights or detour");
  }
  if (!std::isfinite(settings.command_timeout) || settings.command_timeout <= 0.0) {
    throw std::invalid_argument("The command timeout must be positive and finite");
  }
  // With a floor the robot drives with both wheels at it or faster and turns in place with
  // both wheels at it, so the speed limits have to leave room for both.
  const double floor = settings.wheel_speed_floor;
  if (floor > settings.max_linear_speed ||
    (settings.wheel_speed_limit > 0.0 && floor > settings.wheel_speed_limit) ||
    floor > 0.5 * settings.track_width * settings.max_angular_speed)
  {
    throw std::invalid_argument(
            "The wheel speed floor exceeds the linear, angular or wheel speed limit");
  }
  wheel_min_speed_ = floor;
  if (settings.use_sg_filter) {
    if (settings.sg_filter_half_window_size >= settings.prediction_steps) {
      throw std::invalid_argument(
              "The Savitzky-Golay half window must be shorter than the prediction horizon");
    }
    filter_coefficients_ = savitzky_golay_coefficients(
      settings.sg_filter_half_window_size, settings.sg_filter_poly_order);
    filter_history_.resize(settings.sg_filter_half_window_size);
  }
  const auto size = static_cast<std::size_t>(settings.samples) * settings.prediction_steps;
  noise_.resize(size);
  controls_.resize(size);
  states_.resize(size);
  costs_.resize(settings.samples);
  nominal_.resize(settings.prediction_steps);
  sample_noise();
}

bool MppiCore::set_wheel_speed_limits(double minimum, double maximum)
{
  if (!std::isfinite(minimum) || !std::isfinite(maximum) || minimum < 0.0 || maximum <= 0.0 ||
    minimum > std::min(maximum, settings_.max_linear_speed))
  {
    return false;
  }
  if (minimum != wheel_min_speed_ || maximum != settings_.wheel_speed_limit) {
    wheel_min_speed_ = minimum;
    settings_.wheel_speed_limit = maximum;
    maneuver_ = Maneuver::drive;
    reset();
  }
  return true;
}

void MppiCore::set_route(std::vector<Pose> route)
{
  if (!std::all_of(route.begin(), route.end(), finite)) {
    throw std::invalid_argument("The route contains a non-finite pose");
  }
  route_.clear();
  arc_.clear();
  for (const auto & point : route) {
    const double span = route_.empty() ? 0.0 : distance(route_.back(), point);
    if (!route_.empty() && span < 1e-6) {
      route_.back() = point;  // Keep the requested final yaw for a rotation in place.
      continue;
    }
    arc_.push_back(arc_.empty() ? 0.0 : arc_.back() + span);
    route_.push_back(point);
  }
  progress_ = 0.0;
  margin_floor_ = 0.0;
  margin_free_solves_ = 0;
  margin_arriving_ = false;
  clear_detour();
  maneuver_ = Maneuver::drive;
  reset();
}

Pose MppiCore::pose_at(double arc) const
{
  if (arc >= arc_.back()) {
    return route_.back();
  }
  const auto end = std::upper_bound(arc_.begin(), arc_.end(), arc) - arc_.begin();
  const auto & a = route_[end - 1];
  const auto & b = route_[end];
  const double ratio = (arc - arc_[end - 1]) / (arc_[end] - arc_[end - 1]);
  return {a.x + ratio * (b.x - a.x), a.y + ratio * (b.y - a.y),
    std::atan2(b.y - a.y, b.x - a.x)};
}

double MppiCore::project(const Pose & pose, double progress) const
{
  if (progress >= arc_.back()) {
    return progress;
  }
  // Bound projection to nearby segments to preserve ordering at path crossings.
  const double end = std::min(arc_.back(), progress + std::max(0.4, settings_.max_linear_speed * 0.3));
  auto segment = std::upper_bound(arc_.begin(), arc_.end(), progress) - arc_.begin();
  double closest_arc = progress;
  double closest_distance = distance(pose, pose_at(progress));
  for (; segment < static_cast<decltype(segment)>(arc_.size()) && arc_[segment - 1] < end; ++segment) {
    const auto & a = route_[segment - 1];
    const auto & b = route_[segment];
    const double span = arc_[segment] - arc_[segment - 1];
    const double along = ((pose.x - a.x) * (b.x - a.x) + (pose.y - a.y) * (b.y - a.y)) / span;
    const double projected = std::clamp(
      arc_[segment - 1] + along, std::max(arc_[segment - 1], progress),
      std::min(arc_[segment], end));
    const double error = distance(pose, pose_at(projected));
    if (error < closest_distance) {
      closest_distance = error;
      closest_arc = projected;
    }
  }
  return closest_arc;
}

void MppiCore::update_progress(const Pose & pose)
{
  progress_ = project(pose, progress_);
}

VOmega MppiCore::limit(VOmega input, bool rotate_only) const
{
  input.v = rotate_only ? 0.0 : std::clamp(input.v, 0.0, settings_.max_linear_speed);
  input.omega = std::clamp(input.omega, -settings_.max_angular_speed, settings_.max_angular_speed);
  const double half_track = 0.5 * settings_.track_width;
  if (wheel_min_speed_ > 0.0) {
    // Forward rollouts keep both wheels at the floor or faster. Sharper turns are made in place.
    const double fastest = settings_.wheel_speed_limit > 0.0 ?
      settings_.wheel_speed_limit : no_path;
    input.v = std::clamp(input.v, wheel_min_speed_, std::min(settings_.max_linear_speed, fastest));
    const double max_turn = std::min(input.v - wheel_min_speed_, fastest - input.v) / half_track;
    input.omega = std::clamp(input.omega, -max_turn, max_turn);
    return input;
  }
  const double fastest_wheel = input.v + half_track * std::abs(input.omega);
  if (settings_.wheel_speed_limit > 0.0 && fastest_wheel > settings_.wheel_speed_limit) {
    const double scale = settings_.wheel_speed_limit / fastest_wheel;
    input.v *= scale;
    input.omega *= scale;
  }
  return input;
}

MppiCore::Tracking MppiCore::track(bool rotate_only, const Pose & pose, double progress) const
{
  const double horizon = settings_.prediction_steps * settings_.prediction_step;
  const double reach = std::min(settings_.reference_speed, settings_.max_linear_speed) * horizon;
  Tracking tracking{
    rotate_only, rotate_only || arc_.back() - progress <= reach, pose_at(progress + reach),
    2.0 * settings_.xy_goal_tolerance, {}, false};
  const double end = progress + settings_.max_linear_speed * horizon + tracking.lookahead;
  tracking.detoured = detoured(progress - detour_spacing, end + detour_spacing);
  if (tracking.detoured) {
    // The window follows the way around the obstacles, from where the pose is on that way.
    const double from = detour_position(pose);
    tracking.target = followed_pose(from + reach);
    const double spacing = 0.5 * detour_spacing;
    const double last = from + end - progress;
    for (double length = std::max(0.0, from - spacing); length < last; length += spacing) {
      const auto a = followed_pose(length);
      const auto b = followed_pose(length + spacing);
      const double span = distance(a, b);
      if (span > 1e-6) {
        tracking.window.push_back({a.x, a.y, b.x - a.x, b.y - a.y, span});
      }
    }
    return tracking;
  }
  auto segment = std::min<std::size_t>(
    std::upper_bound(arc_.begin(), arc_.end(), progress) - arc_.begin(), arc_.size() - 1);
  for (; segment > 0 && segment < arc_.size() && arc_[segment - 1] <= end; ++segment) {
    const auto & a = route_[segment - 1];
    const auto & b = route_[segment];
    const double length = arc_[segment] - arc_[segment - 1];
    tracking.window.push_back({a.x, a.y, b.x - a.x, b.y - a.y, length});
  }
  return tracking;
}

Pose MppiCore::detour_pose(long sample, int offset) const
{
  auto pose = pose_at(std::min(sample * detour_spacing, arc_.back()));
  const double across = offset * detour_step;
  pose.x -= across * std::sin(pose.yaw);
  pose.y += across * std::cos(pose.yaw);
  return pose;
}

bool MppiCore::detoured(double from, double to) const
{
  for (const auto & node : detour_nodes_) {
    const double arc = node.sample * detour_spacing;
    if (node.offset != 0 && arc >= from && arc <= to) {
      return true;
    }
  }
  return false;
}

double MppiCore::detour_position(const Pose & pose) const
{
  double closest = no_path, position = 0.0;
  for (std::size_t i = 1; i < detour_.size(); ++i) {
    const auto & a = detour_[i - 1];
    const auto & b = detour_[i];
    const double span = detour_length_[i] - detour_length_[i - 1];
    if (!(span > 0.0)) {
      continue;
    }
    const double x = pose.x - a.x, y = pose.y - a.y;
    const double ratio = std::clamp(
      (x * (b.x - a.x) + y * (b.y - a.y)) / square(span), 0.0, 1.0);
    const double error = square(x - ratio * (b.x - a.x)) + square(y - ratio * (b.y - a.y));
    if (error < closest) {
      closest = error;
      position = detour_length_[i - 1] + ratio * span;
    }
  }
  return position;
}

Pose MppiCore::followed_pose(double length) const
{
  if (detour_.empty()) {
    return pose_at(progress_ + length);
  }
  if (length >= detour_length_.back()) {
    // Behind its last node the way goes on along the route.
    const double arc = std::min(detour_nodes_.back().sample * detour_spacing, arc_.back());
    return pose_at(arc + length - detour_length_.back());
  }
  const auto end = std::upper_bound(
    detour_length_.begin(), detour_length_.end(), std::max(length, 0.0)) - detour_length_.begin();
  const auto & a = detour_[end - 1];
  const auto & b = detour_[end];
  const double ratio = (std::max(length, 0.0) - detour_length_[end - 1]) /
    (detour_length_[end] - detour_length_[end - 1]);
  return {a.x + ratio * (b.x - a.x), a.y + ratio * (b.y - a.y),
    std::atan2(b.y - a.y, b.x - a.x)};
}

Pose MppiCore::pose_ahead(const Pose & pose, double progress, double distance) const
{
  if (!detoured(progress - detour_spacing, progress + distance + detour_spacing)) {
    return pose_at(progress + distance);
  }
  return followed_pose(detour_position(pose) + distance);
}

void MppiCore::follow_detour(std::vector<DetourNode> nodes)
{
  detour_nodes_ = std::move(nodes);
  detour_.clear();
  detour_length_.clear();
  for (const auto & node : detour_nodes_) {
    const auto pose = detour_pose(node.sample, node.offset);
    detour_length_.push_back(
      detour_.empty() ? 0.0 : detour_length_.back() + distance(detour_.back(), pose));
    detour_.push_back(pose);
  }
}

void MppiCore::clear_detour()
{
  follow_detour({});
  detour_search_.clear();
}

void MppiCore::update_margin(const MapCost & here, const VOmega & measured)
{
  if (here.margin > 0.0) {
    margin_free_solves_ = 0;
    const bool standing = last_command_.v == 0.0 && last_command_.omega == 0.0;
    const double creep = std::max(0.5 * wheel_min_speed_, 0.02);
    const bool at_rest = std::abs(measured.v) <= creep &&
      0.5 * settings_.track_width * std::abs(measured.omega) <= creep;
    if (!(margin_floor_ > 0.0)) {
      margin_arriving_ = true;
    }
    if (!(margin_floor_ > 0.0) || here.margin < margin_floor_ ||
      (standing && here.margin > margin_floor_ + 2.0 * margin_tolerance) ||
      (standing && margin_arriving_ && here.margin > margin_floor_))
    {
      // The robot came to stand in a margin, because somebody stepped up to it or stood there
      // when the route was started. Or it has moved out of the margin a little. Or it stands,
      // and the obstacle came closer by more than localization scatters. Or an obstacle came
      // up in front of it, and it is still rolling into the margin while it stops: the depth
      // counts from where it comes to rest.
      margin_floor_ = here.margin;
    }
    if (!standing || at_rest) {
      margin_arriving_ = false;
    }
  } else if (margin_floor_ > 0.0) {
    // At the edge of a margin the next pose may lie a little within it again. The margin
    // counts as left when the robot has stayed out of it for a while.
    margin_floor_ = ++margin_free_solves_ < margin_release_solves ? least_margin : 0.0;
  }
}

double MppiCore::margin_limit() const
{
  return margin_floor_ > 0.0 ? margin_floor_ + margin_tolerance : 0.0;
}

void MppiCore::plan_detour(const Pose & pose, const Costmap & costmap)
{
  detour_expansions_ = 0;
  if (!costmap || settings_.detour_range <= 0.0 || settings_.detour_max_offset <= 0.0) {
    clear_detour();
    return;
  }
  // The route ahead of the robot is sampled every detour_spacing, and each sample can move
  // sideways in steps of detour_step.
  const long first = static_cast<long>(progress_ / detour_spacing);
  const long last = static_cast<long>(
    std::ceil(std::min(progress_ + settings_.detour_range, arc_.back()) / detour_spacing));
  const auto count = static_cast<std::size_t>(last - first + 1);
  const int widest = static_cast<int>(settings_.detour_max_offset / detour_step + 1e-9);
  const int width = 2 * widest + 1;

  std::vector<Pose> centers(count);
  std::vector<double> on_route(count);
  for (std::size_t i = 0; i < count; ++i) {
    centers[i] = detour_pose(first + static_cast<long>(i), 0);
    // The cells of a margin count by their depth here, above every cost outside of a margin.
    const auto map = costmap(centers[i]);
    on_route[i] = map.margin > 0.0 ? 1.0 + map.margin : map.collision;
  }
  // Cost that falls along the route from the robot on, down to zero, comes from an obstacle
  // behind or beside the robot. The robot leaves it by driving on, so it is nothing to go
  // around, and the samples up to its end are passed free of charge.
  std::size_t left_behind = 0;
  while (left_behind + 1 < count && on_route[left_behind + 1] < on_route[left_behind]) {
    ++left_behind;
  }
  if (on_route[left_behind] > 0.0) {
    left_behind = 0;
  }
  // Without cost on the route ahead and without a detour to return from, the route stays as
  // recorded, and the search ends.
  bool obstructed = false;
  for (std::size_t i = left_behind; i < count; ++i) {
    obstructed = obstructed || !(on_route[i] <= 0.0);
  }
  for (const auto & node : detour_nodes_) {
    obstructed = obstructed || (node.offset != 0 && node.sample >= first);
  }
  if (!obstructed || widest < 1) {
    clear_detour();
    return;
  }

  // The search goes on from the solve before on the same lattice. A new lattice is laid for
  // the first search, and when the examined range reaches the end of the one before. The
  // route ends where it was recorded, so at its last sample a way arrives only on the route.
  const long route_last = static_cast<long>(std::ceil(arc_.back() / detour_spacing));
  if (detour_search_.empty() || detour_search_.rows() != width || first < lattice_first_ ||
    last >= lattice_first_ + detour_search_.columns())
  {
    const long length = std::max(
      last - first, std::lround(detour_lattice_ranges * settings_.detour_range / detour_spacing));
    const long end = std::min(route_last, first + length);
    lattice_first_ = first;
    detour_search_.reset(static_cast<int>(end - first + 1), width, end == route_last ? widest : -1);
  }
  const long lattice_last = lattice_first_ + detour_search_.columns() - 1;

  // What the costmap holds for the robot on every node of the examined range, with each of
  // these yaws. The costmap may be called from several threads at once.
  const long yaws = static_cast<long>(detour_yaws.size());
  std::vector<MapCost> maps(count * width * yaws);
  #pragma omp parallel for schedule(static)
  for (long index = 0; index < static_cast<long>(maps.size()); ++index) {
    const auto & center = centers[index / (width * yaws)];
    const double offset = (index / yaws % width - widest) * detour_step;
    maps[index] = costmap(
      {center.x - offset * std::sin(center.yaw), center.y + offset * std::cos(center.yaw),
        center.yaw + detour_yaws[index % yaws]});
  }
  // The offset that the detour of the last solve had at each sample, where it had one.
  std::vector<int> kept(lattice_last - first + 1, no_offset);
  for (const auto & node : detour_nodes_) {
    if (node.sample >= first && node.sample <= lattice_last) {
      kept[node.sample - first] = node.offset;
    }
  }
  // What a pose adds to the weight of its node: its collision cost on a scale that rises
  // steeply towards an obstacle. The robot must not stand on a lethal cell, and a robot
  // outside of every margin enters none. A robot that stands within one may be where it lies
  // no deeper in a margin than the rollouts may, at a weight that leads the way out of the
  // margin.
  const double deepest = margin_limit();
  const auto added = [&](std::size_t i, int k, long yaw) {
      double cost = std::max(maps[(i * width + k + widest) * yaws + yaw].collision, 0.0);
      const double margin = maps[(i * width + k + widest) * yaws + yaw].margin;
      if (i < left_behind && cost < 1.0) {
        cost = 0.0;
      }
      if (cost < 1.0) {
        return detour_collision_cost * cost / (1.0 - cost);
      }
      return margin > 0.0 && margin <= deepest ?
             detour_margin_cost * (1.0 + margin) : DStarLite::blocked;
    };
  // The weight of a node for a heading: the offset of the node, its distance from the last
  // detour, which keeps the side once chosen, and what its pose adds. D* Lite repairs its
  // search where a weight has changed.
  for (long sample = first; sample <= lattice_last; ++sample) {
    const auto i = static_cast<std::size_t>(sample - first);
    for (int k = -widest; k <= widest; ++k) {
      const double offset = k * detour_step;
      double free = 1.0 + detour_offset_cost * std::abs(offset);
      if (kept[i] != no_offset) {
        free += detour_keep_cost * std::abs(offset - kept[i] * detour_step);
      }
      // Behind the examined range nothing is known yet, and the nodes count as free.
      const bool known = i < count;
      const int column = static_cast<int>(sample - lattice_first_);
      for (long yaw = 0; yaw < yaws; ++yaw) {
        detour_search_.set_weight(
          column, k + widest, static_cast<DStarLite::Heading>(yaw),
          free + (known ? added(i, k, yaw) : 0.0));
      }
    }
  }

  // The way starts at the node beside the robot. The search does not ask whether the robot
  // may be there with the heading it has: it is. To take a step with another heading the
  // robot has to turn there first, and to turn on every later node where the heading of the
  // way changes, so these nodes are ones it may stand on with both. Every node of the way is
  // one that may be entered, so the way never continues behind a wall the robot is passing.
  // Where every way is blocked, it leads as far as the robot can get.
  const double beside = -(pose.x - centers[0].x) * std::sin(centers[0].yaw) +
    (pose.y - centers[0].y) * std::cos(centers[0].yaw);
  const int here = std::clamp(static_cast<int>(std::lround(beside / detour_step)), -widest, widest);
  const double facing = wrap(pose.yaw - centers[0].yaw);
  const auto heading = std::abs(facing) <= 0.25 * pi ? DStarLite::Heading::along :
    std::abs(facing) >= 0.75 * pi ? DStarLite::Heading::none :
    facing > 0.0 ? DStarLite::Heading::up : DStarLite::Heading::down;
  detour_search_.plan(static_cast<int>(first - lattice_first_), here + widest, heading);
  detour_expansions_ = detour_search_.expansions();
  std::vector<DetourNode> nodes;
  bool beside_route = false;
  for (const auto & node : detour_search_.way()) {
    nodes.push_back({lattice_first_ + node.column, node.row - widest});
    beside_route = beside_route || nodes.back().offset != 0;
    // Back on the route behind the examined range, the way stays on it.
    if (nodes.back().sample >= last && nodes.back().offset == 0) {
      break;
    }
  }
  if (!beside_route || nodes.size() < 2) {
    nodes.clear();  // The way is the route.
  }
  follow_detour(std::move(nodes));
}

void MppiCore::sample_noise()
{
  const int steps = settings_.prediction_steps;
  const std::uint64_t draw = mix(mix(settings_.random_seed) + noise_draws_++);
  #pragma omp parallel for schedule(static)
  for (int sample = 0; sample < settings_.samples; ++sample) {
    SampleRandom random{mix(draw + static_cast<std::uint64_t>(sample))};
    std::normal_distribution<double> v_noise(0.0, settings_.sigma[0]);
    std::normal_distribution<double> omega_noise(0.0, settings_.sigma[1]);
    auto * noise = noise_.data() + static_cast<std::size_t>(sample) * steps;
    for (int step = 0; step < steps; ++step) {
      noise[step].v = v_noise(random);
      noise[step].omega = omega_noise(random);
    }
  }
}

bool MppiCore::wheels_modelled() const
{
  return settings_.actuator_time_constant > 0.0 || settings_.wheel_accel_limit > 0.0 ||
         settings_.wheel_decel_limit > 0.0;
}

VOmega MppiCore::drive(Wheels & wheels, const VOmega & command, double dt) const
{
  const double half_track = 0.5 * settings_.track_width;
  const std::array<double, 2> target{
    command.v - half_track * command.omega, command.v + half_track * command.omega};
  std::array<double, 2> mean;
  for (std::size_t i = 0; i < target.size(); ++i) {
    mean[i] = drive_wheel(
      wheels.reference[i], wheels.speed[i], target[i], dt, settings_.actuator_time_constant,
      settings_.wheel_accel_limit, settings_.wheel_decel_limit > 0.0 ?
      settings_.wheel_decel_limit : settings_.wheel_accel_limit);
  }
  return {0.5 * (mean[0] + mean[1]), (mean[1] - mean[0]) / settings_.track_width};
}

void MppiCore::command_sent(const VOmega & command, double time)
{
  if (!std::isfinite(time) || !std::isfinite(command.v) || !std::isfinite(command.omega)) {
    return;
  }
  if (!sent_.empty() && time < sent_.back().time) {
    sent_.clear();  // The clock was set back.
  }
  sent_.push_back({time, command});
  // A replay looks back by the settling time of the wheels and the age of the pose. One older
  // command stays, because the wheels were following it at the start of the replay.
  const double oldest = time - (max_settling_time + max_pose_age + 1.0) -
    settings_.actuator_dead_time;
  while (sent_.size() > 1 && sent_[1].time < oldest) {
    sent_.pop_front();
  }
}

std::optional<MppiCore::Start> MppiCore::predict(const Pose & pose, const Timing & timing) const
{
  if (!std::isfinite(timing.pose_time) || !std::isfinite(timing.command_time)) {
    return std::nullopt;
  }
  const double dead_time = settings_.actuator_dead_time;
  const bool modelled = wheels_modelled();
  // The command of this solve starts to act on the wheels at the end of the prediction.
  const double end = timing.command_time + dead_time;
  const double begin = std::clamp(timing.pose_time, end - max_pose_age, end);
  if (!modelled && begin == end) {
    return std::nullopt;
  }

  // The wheel speeds at the pose time come from the commands before it. The replay starts early
  // enough for the wheels to have forgotten the speeds they are given there.
  double settling = 0.0;
  if (modelled) {
    settling = 5.0 * settings_.actuator_time_constant;
    // The slower of the two limits decides how long a wheel takes to cross its speed range.
    double slowest = settings_.wheel_accel_limit;
    if (settings_.wheel_decel_limit > 0.0 &&
      (slowest == 0.0 || settings_.wheel_decel_limit < slowest))
    {
      slowest = settings_.wheel_decel_limit;
    }
    if (slowest > 0.0) {
      const double fastest = settings_.wheel_speed_limit > 0.0 ? settings_.wheel_speed_limit :
        settings_.max_linear_speed + 0.5 * settings_.track_width * settings_.max_angular_speed;
      settling += 2.0 * fastest / slowest;
    }
    settling = std::min(settling, max_settling_time);
  }
  double time = begin - settling;
  const auto arrival = [&](std::size_t index) {return sent_[index].time + dead_time;};
  // The command at this index is the next one to reach the wheels. The one before it acts on
  // them until it times out.
  std::size_t next = 0;
  while (next < sent_.size() && arrival(next) <= time) {
    ++next;
  }
  Start start{pose, {}, modelled};
  if (modelled && next > 0 && time < arrival(next - 1) + settings_.command_timeout) {
    // The wheels have settled on the command that acts on them at the start of the replay.
    const auto & command = sent_[next - 1].command;
    const double half_track = 0.5 * settings_.track_width;
    start.wheels.reference = {
      command.v - half_track * command.omega, command.v + half_track * command.omega};
    start.wheels.speed = start.wheels.reference;
  }
  while (time < end) {
    VOmega command;
    double until = end;
    if (next > 0) {
      const double expiry = arrival(next - 1) + settings_.command_timeout;
      if (time < expiry) {
        command = sent_[next - 1].command;
        until = std::min(until, expiry);
      }
    }
    if (next < sent_.size()) {
      until = std::min(until, arrival(next));
    }
    // The pose moves in short steps from the time it was measured.
    until = std::min(until, time < begin ? begin : time + pose_step);
    const double dt = until - time;
    const VOmega motion = modelled ? drive(start.wheels, command, dt) : command;
    if (time >= begin) {
      start.pose = advance_midway(start.pose, motion, dt);
    }
    time = until;
    while (next < sent_.size() && arrival(next) <= time) {
      ++next;
    }
  }
  return start;
}

double MppiCore::stage_cost(
  const Pose & state, double forward_speed, const VOmega & input, const VOmega & previous,
  const Tracking & tracking, const MapCost & map) const
{
  const auto & goal = route_.back();
  const double goal_distance = distance(state, goal);

  // Nearest point of the route section ahead of the robot.
  double route_distance = goal_distance;
  Pose ahead = goal;
  if (!tracking.window.empty()) {
    std::size_t nearest = 0;
    double along = 0.0;
    double closest = no_path;
    for (std::size_t i = 0; i < tracking.window.size(); ++i) {
      const auto & segment = tracking.window[i];
      const double x = state.x - segment.x, y = state.y - segment.y;
      const double ratio = std::clamp(
        (x * segment.dx + y * segment.dy) / square(segment.length), 0.0, 1.0);
      const double error = square(x - ratio * segment.dx) + square(y - ratio * segment.dy);
      if (error < closest) {
        closest = error;
        nearest = i;
        along = ratio * segment.length;
      }
    }
    route_distance = std::sqrt(closest);
    // Walk the lookahead distance along the route from there.
    along += tracking.lookahead;
    while (along > tracking.window[nearest].length && nearest + 1 < tracking.window.size()) {
      along -= tracking.window[nearest++].length;
    }
    const auto & segment = tracking.window[nearest];
    const double ratio = std::min(along / segment.length, 1.0);
    ahead = {segment.x + ratio * segment.dx, segment.y + ratio * segment.dy,
      std::atan2(segment.dy, segment.dx)};
  }

  double cost = 0.0;
  if (tracking.goal_in_reach && goal_distance <= settings_.xy_goal_tolerance) {
    // A unicycle cannot correct its heading after it stops, so it turns to the goal yaw here.
    cost += settings_.heading_weight * square(wrap(state.yaw - goal.yaw));
  } else {
    // The reference direction points at the route ahead. It follows the order of the route where
    // the recording passes the same place twice, and it turns gradually before a corner
    // recorded as a turn in place, where the direction of the nearest segment would jump.
    const double yaw = distance(state, ahead) > 1e-6 ?
      std::atan2(ahead.y - state.y, ahead.x - state.x) : ahead.yaw;
    const double heading_error = wrap(state.yaw - yaw);
    const double speed = std::min(settings_.reference_speed, settings_.max_linear_speed);
    cost += settings_.velocity_weight * square(forward_speed * std::cos(heading_error) - speed) +
      settings_.heading_weight * square(heading_error);
  }
  return cost + settings_.distance_weight *
         (tracking.detoured ? route_distance : map.distance.value_or(route_distance)) +
         settings_.control_change_weight[0] * square(input.v - previous.v) +
         settings_.control_change_weight[1] * square(input.omega - previous.omega);
}

double MppiCore::rollout(
  const Start & start, const VOmega * controls, Pose * states, const Tracking & tracking,
  const Costmap & costmap) const
{
  const double input_weight = settings_.lambda * (1.0 - settings_.alpha);
  Pose state = start.pose;
  Wheels wheels = start.wheels;
  VOmega previous = last_command_;
  Clearance clearance(margin_limit(), start.margin);
  double cost = 0.0;
  for (int step = 0; step < settings_.prediction_steps; ++step) {
    const auto & input = controls[step];
    double forward_speed = input.v;
    if (start.wheels_modelled) {
      // The robot moves at the speeds the wheels reach, which trail the inputs.
      const auto motion = drive(wheels, input, settings_.prediction_step);
      state = advance_midway(state, motion, settings_.prediction_step);
      forward_speed = motion.v;
    } else {
      state = advance(state, input, settings_.prediction_step);
    }
    if (states) {
      states[step] = state;
    }
    const auto map = costmap ? costmap(state) : MapCost{};
    cost += stage_cost(state, forward_speed, input, previous, tracking, map) +
      settings_.collision_weight * clearance.cost(map) +
      input_weight * (nominal_[step].v * input.v / settings_.sigma[0] +
      nominal_[step].omega * input.omega / settings_.sigma[1]);
    previous = input;
  }
  const double error = distance(state, tracking.target);
  if (error > settings_.xy_goal_tolerance) {
    cost += settings_.terminal_weight * square(error);
  }
  // A lethal or unknown cell makes the cost infinite or, with a zero weight, not a number.
  return std::isfinite(cost) ? cost : no_path;
}

VOmega MppiCore::smooth(const std::vector<VOmega> & controls)
{
  // The window holds the past commands, the new command and the inputs planned after it.
  const std::size_t half = filter_history_.size();
  VOmega filtered;
  for (std::size_t i = 0; i < filter_coefficients_.size(); ++i) {
    const auto & input = i < half ? filter_history_[i] : controls[i - half];
    filtered.v += filter_coefficients_[i] * input.v;
    filtered.omega += filter_coefficients_[i] * input.omega;
  }
  std::rotate(filter_history_.begin(), filter_history_.begin() + 1, filter_history_.end());
  filter_history_.back() = filtered;
  return filtered;
}

void MppiCore::reset()
{
  // With a wheel speed floor the plan starts at the slowest forward speed. Around zero input
  // every sample would be raised to that same speed, and their costs would not tell them apart.
  std::fill(nominal_.begin(), nominal_.end(), limit({}, false));
  std::fill(filter_history_.begin(), filter_history_.end(), VOmega{});
  last_command_ = {};
}

std::optional<Solution> MppiCore::solve(
  const Pose & pose, const VOmega & measured, const Costmap & costmap)
{
  return optimize(pose, measured, costmap, nullptr);
}

std::optional<Solution> MppiCore::solve(
  const Pose & pose, const VOmega & measured, const Costmap & costmap, const Timing & timing)
{
  return optimize(pose, measured, costmap, &timing);
}

std::optional<Solution> MppiCore::optimize(
  const Pose & pose, const VOmega & measured, const Costmap & costmap, const Timing * timing)
{
  const auto started = std::chrono::steady_clock::now();
  optimal_.clear();
  if (route_.empty() || !finite(pose) || !std::isfinite(measured.v) ||
    !std::isfinite(measured.omega))
  {
    return std::nullopt;
  }
  update_progress(pose);
  const MapCost here = costmap ? costmap(pose) : MapCost{};
  update_margin(here, measured);
  plan_detour(pose, costmap);
  const auto & goal = route_.back();
  const bool rotate_only = arc_.back() - progress_ <= 2.0 * settings_.xy_goal_tolerance &&
    distance(pose, goal) <= settings_.xy_goal_tolerance;
  if (rotate_only && std::abs(wrap(goal.yaw - pose.yaw)) <= settings_.yaw_goal_tolerance) {
    reset();
    return Solution{{}, true};
  }
  if (wheel_min_speed_ > 0.0) {
    const auto lookahead = pose_ahead(pose, progress_, 2.0 * settings_.xy_goal_tolerance);
    const double target = rotate_only ? goal.yaw :
      std::atan2(lookahead.y - pose.y, lookahead.x - pose.x);
    const double error = wrap(target - pose.yaw);
    const double half_track = 0.5 * settings_.track_width;
    if (maneuver_ == Maneuver::drive && (rotate_only || std::abs(error) > pi / 4.0)) {
      maneuver_ = Maneuver::brake;
    } else if (maneuver_ == Maneuver::turn) {
      // A sign change near half a turn is the angle wrapping, not the target being passed.
      const bool passed = error * turn_direction_ < 0.0 && std::abs(error) < pi / 2.0;
      if (passed || (!rotate_only && std::abs(error) <= pi / 8.0)) {
        maneuver_ = Maneuver::brake;
      }
    }
    if (maneuver_ == Maneuver::brake) {
      // Sensorless ESCs start a wheel at the floor speed and reverse it only from rest. Both
      // wheels stop between driving and turning so that they start the next maneuver together.
      reset();
      const double creep = 0.5 * wheel_min_speed_;
      if (std::abs(measured.v) > creep || half_track * std::abs(measured.omega) > creep) {
        return Solution{};
      }
      if (rotate_only || std::abs(error) > pi / 8.0) {
        maneuver_ = Maneuver::turn;
        turn_direction_ = std::copysign(1.0, error);
      } else {
        maneuver_ = Maneuver::drive;
      }
    }
    if (maneuver_ == Maneuver::turn) {
      reset();
      const double min_turn = wheel_min_speed_ / half_track;
      const double max_turn = settings_.wheel_speed_limit > 0.0 ?
        std::min(settings_.max_angular_speed, settings_.wheel_speed_limit / half_track) :
        settings_.max_angular_speed;
      if (max_turn < min_turn) {
        return std::nullopt;
      }
      // The wheels slow down within their limit, and the robot has turned on since the pose
      // was measured. The turn slows down early enough to come to rest at its target with
      // both. At the full rate the robot passes the target by more than the turn allows,
      // turns back, passes it again, and goes on like that.
      double fastest = max_turn;
      const double wheel_decel = settings_.wheel_decel_limit > 0.0 ?
        settings_.wheel_decel_limit : settings_.wheel_accel_limit;
      if (wheel_decel > 0.0) {
        const double decel = turn_braking_share * wheel_decel / half_track;
        double delay = settings_.actuator_dead_time + settings_.actuator_time_constant;
        if (timing && std::isfinite(timing->pose_time) && std::isfinite(timing->command_time)) {
          delay += std::clamp(timing->command_time - timing->pose_time, 0.0, max_pose_age);
        }
        fastest = std::sqrt(square(decel * delay) + 2.0 * decel * std::abs(error)) - decel * delay;
      }
      // The direction is kept for the whole turn so the ESCs can complete acquisition.
      const double rate = turn_direction_ *
        std::clamp(std::min(3.0 * std::abs(error), fastest), min_turn, max_turn);
      if (costmap) {
        // The body swings around the base frame. The turn goes on while the poses it reaches
        // next are ones the robot may be on.
        if (!std::isfinite(here.collision) && !(here.margin > 0.0)) {
          return std::nullopt;
        }
        Clearance clearance(margin_limit(), here.margin);
        for (int step = 1; step <= turn_lookahead_steps; ++step) {
          const Pose ahead{pose.x, pose.y, pose.yaw + step * rate * settings_.prediction_step};
          if (!std::isfinite(clearance.cost(costmap(ahead)))) {
            return std::nullopt;
          }
        }
      }
      return Solution{{0.0, rate}, false};
    }
  }

  // The measured pose decided the progress and the maneuver above. The rollouts start where the
  // robot is predicted to be when this command reaches the wheels, and follow the route from
  // the position of that pose along it.
  Start start{pose, {}, false};
  double progress = progress_;
  if (timing) {
    if (const auto predicted = predict(pose, *timing)) {
      start = *predicted;
      progress = project(start.pose, progress_);
    }
  }
  if (costmap) {
    start.margin = costmap(start.pose).margin;
  }
  const auto tracking = track(rotate_only, start.pose, progress);
  const int samples = settings_.samples;
  const int steps = settings_.prediction_steps;
  if (!settings_.reduce_computation) {
    sample_noise();
  }

  // Sample around the previous solution, and around zero input for the exploring share.
  const int exploiting = static_cast<int>((1.0 - settings_.exploration) * samples);
  #pragma omp parallel for schedule(static)
  for (int sample = 0; sample < samples; ++sample) {
    const auto row = static_cast<std::size_t>(sample) * steps;
    for (int step = 0; step < steps; ++step) {
      VOmega input = noise_[row + step];
      if (sample < exploiting) {
        input.v += nominal_[step].v;
        input.omega += nominal_[step].omega;
      }
      controls_[row + step] = limit(input, rotate_only);
    }
    costs_[sample] = rollout(
      start, controls_.data() + row, states_.data() + row, tracking, costmap);
  }

  const auto best = std::min_element(costs_.begin(), costs_.end());
  if (!std::isfinite(*best)) {
    // The start of the rejected rollouts is kept, so that they can still be drawn.
    optimal_.assign(1, start.pose);
    reset();
    return std::nullopt;
  }

  // Add the noise of each sample to the previous solution, weighted by its cost.
  double total = 0.0;
  for (const double cost : costs_) {
    total += std::exp(-(cost - *best) / settings_.lambda);
  }
  auto optimum = nominal_;
  for (int sample = 0; sample < samples; ++sample) {
    const double weight = std::exp(-(costs_[sample] - *best) / settings_.lambda) / total;
    const auto * noise = noise_.data() + static_cast<std::size_t>(sample) * steps;
    for (int step = 0; step < steps; ++step) {
      optimum[step].v += weight * noise[step].v;
      optimum[step].omega += weight * noise[step].omega;
    }
  }
  if (settings_.use_sg_filter) {
    optimum.front() = smooth(optimum);
  }
  for (auto & input : optimum) {
    input = limit(input, rotate_only);
  }

  optimal_.resize(steps + 1);
  optimal_.front() = start.pose;
  if (!std::isfinite(rollout(start, optimum.data(), optimal_.data() + 1, tracking, costmap))) {
    // The weighted mean of collision-free inputs can still produce a collision.
    const auto row = static_cast<std::size_t>(best - costs_.begin()) * steps;
    std::copy_n(controls_.begin() + row, steps, optimum.begin());
    std::copy_n(states_.begin() + row, steps, optimal_.begin() + 1);
  }

  last_command_ = optimum.front();
  nominal_ = std::move(optimum);
  calculation_time_ms_ = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  return Solution{last_command_, false};
}

const std::vector<Pose> & MppiCore::optimal_trajectory() const
{
  return optimal_;
}

std::vector<std::vector<Pose>> MppiCore::elite_trajectories(std::size_t count) const
{
  std::vector<std::vector<Pose>> trajectories;
  if (optimal_.empty()) {
    return trajectories;
  }
  std::vector<std::size_t> rank(costs_.size());
  std::iota(rank.begin(), rank.end(), 0);
  count = std::min(count, rank.size());
  std::partial_sort(rank.begin(), rank.begin() + count, rank.end(),
    [this](std::size_t a, std::size_t b) {return costs_[a] < costs_[b];});
  const std::size_t steps = settings_.prediction_steps;
  for (std::size_t i = 0; i < count && std::isfinite(costs_[rank[i]]); ++i) {
    const auto row = states_.begin() + rank[i] * steps;
    trajectories.emplace_back(row, row + steps);
  }
  return trajectories;
}

const std::vector<Pose> & MppiCore::sampled_states() const
{
  return states_;
}

const std::vector<double> & MppiCore::sample_costs() const
{
  return costs_;
}

const std::vector<Pose> & MppiCore::detour() const
{
  return detour_;
}

std::size_t MppiCore::detour_expansions() const
{
  return detour_expansions_;
}

bool MppiCore::turning_in_place() const
{
  return maneuver_ != Maneuver::drive;
}

double MppiCore::calculation_time_ms() const
{
  return calculation_time_ms_;
}
}  // namespace mppi_unicycle
