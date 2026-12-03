#include "mppi_unicycle/core.hpp"

#include <algorithm>
#include <chrono>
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
: settings_(settings)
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
    settings.wheel_decel_limit,
  };
  if (settings.samples < 3 || settings.prediction_steps < 2 ||
    !std::all_of(positive.begin(), positive.end(),
      [](double value) {return std::isfinite(value) && value > 0.0;}) ||
    !std::all_of(nonnegative.begin(), nonnegative.end(),
      [](double value) {return std::isfinite(value) && value >= 0.0;}) ||
    !(settings.exploration >= 0.0 && settings.exploration <= 1.0) ||
    !(settings.alpha >= 0.0 && settings.alpha <= 1.0))
  {
    throw std::invalid_argument("Invalid MPPI horizon, noise, limits, or cost weights");
  }
  const int points = settings.sampling_control_points;
  if (points != 0 && (points < 2 || points > settings.prediction_steps)) {
    throw std::invalid_argument(
            "sampling_control_points must be zero or between 2 and prediction_steps");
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
  if (points > 0 && points < settings.prediction_steps) {
    noise_points_.resize(static_cast<std::size_t>(settings.samples) * points);
    noise_interpolation_.reserve(settings.prediction_steps);
    for (int step = 0; step < settings.prediction_steps; ++step) {
      const double position = static_cast<double>(step) * (points - 1) /
        (settings.prediction_steps - 1);
      const int segment = std::min(static_cast<int>(position), points - 2);
      const double t = position - segment, t2 = t * t, t3 = t2 * t;
      // Uniform Catmull-Rom basis. Repeating the endpoint supplies the missing outer point
      // at each end. The first and last prediction inputs land on the endpoint control points.
      noise_interpolation_.push_back({
        {std::max(0, segment - 1), segment, segment + 1, std::min(points - 1, segment + 2)},
        {-0.5 * t + t2 - 0.5 * t3, 1.0 - 2.5 * t2 + 1.5 * t3,
          0.5 * t + 2.0 * t2 - 1.5 * t3, -0.5 * t2 + 0.5 * t3}});
    }
  }
  sample_noise();
}

bool MppiCore::set_wheel_speed_limits(double minimum, double maximum)
{
  if (!std::isfinite(minimum) || !std::isfinite(maximum) || minimum < 0.0 || maximum <= 0.0 ||
    minimum > std::min({maximum, settings_.max_linear_speed,
      0.5 * settings_.track_width * settings_.max_angular_speed}))
  {
    return false;
  }
  if (minimum != wheel_min_speed_ || maximum != settings_.wheel_speed_limit) {
    wheel_min_speed_ = minimum;
    settings_.wheel_speed_limit = maximum;
    reset();
  }
  return true;
}

void MppiCore::set_route(std::vector<Pose> route, std::vector<RouteInterval> no_detour_zones)
{
  if (!std::all_of(route.begin(), route.end(), finite)) {
    throw std::invalid_argument("The route contains a non-finite pose");
  }
  std::vector<Pose> points;
  std::vector<double> arcs;
  points.reserve(route.size());
  arcs.reserve(route.size());
  for (const auto & point : route) {
    const double span = points.empty() ? 0.0 : distance(points.back(), point);
    if (!points.empty() && span < 1e-6) {
      points.back() = point;  // Keep the requested final yaw for a rotation in place.
      continue;
    }
    arcs.push_back(arcs.empty() ? 0.0 : arcs.back() + span);
    points.push_back(point);
  }
  const double length = arcs.empty() ? 0.0 : arcs.back();
  for (auto & zone : no_detour_zones) {
    if (!std::isfinite(zone.start) || !std::isfinite(zone.end) ||
      zone.start < 0.0 || zone.start > zone.end || zone.end > length + 1e-6)
    {
      throw std::invalid_argument("No-detour zones must lie along the path of the goal");
    }
    zone.start = std::min(zone.start, length);
    zone.end = std::min(zone.end, length);
  }
  std::sort(
    no_detour_zones.begin(), no_detour_zones.end(),
    [](const auto & a, const auto & b) {return a.start < b.start;});
  no_detour_zones_.clear();
  for (const auto & zone : no_detour_zones) {
    if (!no_detour_zones_.empty() && zone.start <= no_detour_zones_.back().end) {
      no_detour_zones_.back().end = std::max(no_detour_zones_.back().end, zone.end);
    } else {
      no_detour_zones_.push_back(zone);
    }
  }
  route_ = std::move(points);
  arc_ = std::move(arcs);
  progress_ = 0.0;
  margin_floor_ = 0.0;
  margin_free_solves_ = 0;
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
    const double fastest = settings_.wheel_speed_limit > 0.0 ?
      settings_.wheel_speed_limit : no_path;
    // The feasible controls are forward arcs, turns in place and a stop. Project every
    // candidate onto the same actuator limits, including the weighted MPPI solution.
    if (input.v < 0.5 * wheel_min_speed_) {
      const double turn_speed = half_track * std::abs(input.omega);
      if (turn_speed < 0.5 * wheel_min_speed_) {
        return {};
      }
      const double max_turn = std::min(settings_.max_angular_speed, fastest / half_track);
      return {0.0, std::copysign(
        std::clamp(std::abs(input.omega), wheel_min_speed_ / half_track, max_turn), input.omega)};
    }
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

MppiCore::Tracking MppiCore::track(bool rotate_only, double progress) const
{
  const double horizon = settings_.prediction_steps * settings_.prediction_step;
  const double reach = std::min(settings_.reference_speed, settings_.max_linear_speed) * horizon;
  Tracking tracking{
    rotate_only || arc_.back() - progress <= reach, pose_at(progress + reach),
    2.0 * settings_.xy_goal_tolerance, {}};
  const double end = progress + settings_.max_linear_speed * horizon + tracking.lookahead;
  auto segment = std::min<std::size_t>(
    std::upper_bound(arc_.begin(), arc_.end(), progress) - arc_.begin(), arc_.size() - 1);
  for (; segment > 0 && segment < arc_.size() && arc_[segment - 1] <= end; ++segment) {
    const auto & a = route_[segment - 1];
    const auto & b = route_[segment];
    const double length = arc_[segment] - arc_[segment - 1];
    tracking.window.push_back({a.x, a.y, b.x - a.x, b.y - a.y, length, arc_[segment - 1]});
  }
  return tracking;
}

void MppiCore::update_margin(const MapCost & here)
{
  if (here.margin > 0.0) {
    margin_free_solves_ = 0;
    const bool standing = last_command_.v == 0.0 && last_command_.omega == 0.0;
    if (!(margin_floor_ > 0.0) || here.margin < margin_floor_ ||
      (standing && here.margin > margin_floor_ + 2.0 * margin_tolerance))
    {
      // The robot came to stand in a margin, because somebody stepped up to it or stood there
      // when the route was started. Or it has moved out of the margin a little. Or it stands,
      // and the obstacle came closer by more than localization scatters.
      margin_floor_ = here.margin;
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

void MppiCore::sample_noise()
{
  const int steps = settings_.prediction_steps;
  const bool interpolate = !noise_interpolation_.empty();
  const int points = interpolate ? settings_.sampling_control_points : steps;
  const std::uint64_t draw = mix(mix(settings_.random_seed) + noise_draws_++);
  #pragma omp parallel for schedule(static)
  for (int sample = 0; sample < settings_.samples; ++sample) {
    SampleRandom random{mix(draw + static_cast<std::uint64_t>(sample))};
    std::normal_distribution<double> v_noise(0.0, settings_.sigma[0]);
    std::normal_distribution<double> omega_noise(0.0, settings_.sigma[1]);
    auto * noise = noise_.data() + static_cast<std::size_t>(sample) * steps;
    auto * knots = interpolate ?
      noise_points_.data() + static_cast<std::size_t>(sample) * points : noise;
    for (int point = 0; point < points; ++point) {
      knots[point].v = v_noise(random);
      knots[point].omega = omega_noise(random);
    }
    if (interpolate) {
      for (int step = 0; step < steps; ++step) {
        VOmega input;
        const auto & blend = noise_interpolation_[step];
        for (std::size_t i = 0; i < blend.points.size(); ++i) {
          input.v += blend.weights[i] * knots[blend.points[i]].v;
          input.omega += blend.weights[i] * knots[blend.points[i]].omega;
        }
        noise[step] = input;
      }
    }
  }
}

VOmega MppiCore::explore(int sample, int count, int step, VOmega noise) const
{
  // Explore sustained steering in both directions and turns followed by forward motion.
  // Step-wise noise around the last solution alone rarely samples a complete turn.
  const int pair = sample / 2;
  const double direction = sample % 2 == 0 ? -1.0 : 1.0;
  const double fraction = (pair / 3 + 1.0) / std::ceil(count / 6.0);
  const double angular = direction * settings_.max_angular_speed;
  const double speed = std::min(settings_.reference_speed, settings_.max_linear_speed);
  const int steps = settings_.prediction_steps;
  if (pair % 3 == 0 && count > 2) {
    const double forward = std::max(
      0.65 * speed, wheel_min_speed_ + 0.5 * settings_.track_width * std::abs(angular * fraction));
    return {forward + noise.v, angular * fraction + noise.omega};
  }
  const int turn_steps = pair % 3 == 1 ? static_cast<int>(fraction * steps) : steps;
  if (step < turn_steps) {
    return {0.0, angular + noise.omega};
  }
  return {speed + noise.v, noise.omega};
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
  Start start{pose, {}, modelled, {}};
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

MppiCore::RouteMatch MppiCore::match(const Pose & pose, const Tracking & tracking) const
{
  if (tracking.window.empty()) {
    return {0, 0.0, arc_.back(), distance(pose, route_.back())};
  }
  RouteMatch nearest{};
  double closest = no_path;
  for (std::size_t i = 0; i < tracking.window.size(); ++i) {
    const auto & segment = tracking.window[i];
    const double x = pose.x - segment.x, y = pose.y - segment.y;
    const double ratio = std::clamp(
      (x * segment.dx + y * segment.dy) / square(segment.length), 0.0, 1.0);
    const double error = square(x - ratio * segment.dx) + square(y - ratio * segment.dy);
    if (error < closest) {
      closest = error;
      const double along = ratio * segment.length;
      nearest = {i, along, segment.arc + along, 0.0};
    }
  }
  nearest.distance = std::sqrt(closest);
  return nearest;
}

bool MppiCore::leaves_no_detour_zone(const RouteMatch & previous, const RouteMatch & next) const
{
  if (next.distance <= settings_.xy_goal_tolerance) {
    return false;
  }
  const double first = std::min(previous.arc, next.arc);
  const double last = std::max(previous.arc, next.arc);
  const auto zone = std::lower_bound(
    no_detour_zones_.begin(), no_detour_zones_.end(), first,
    [](const RouteInterval & interval, double arc) {return interval.end < arc;});
  // An off-route start can recover into the corridor. A stopped or turning robot can stay
  // where it is, and travel outside the corridor must bring it closer to the route.
  return zone != no_detour_zones_.end() && zone->start <= last &&
         (next.distance > previous.distance + 1e-6 ||
         (std::abs(next.arc - previous.arc) > 1e-6 && next.distance >= previous.distance - 1e-6));
}

double MppiCore::stage_cost(
  const Pose & state, double forward_speed, const VOmega & input, const VOmega & previous,
  const Tracking & tracking, const RouteMatch & nearest, const MapCost & map) const
{
  const auto & goal = route_.back();
  const double goal_distance = distance(state, goal);
  Pose ahead = goal;
  if (!tracking.window.empty()) {
    std::size_t index = nearest.segment;
    double along = nearest.along + tracking.lookahead;
    while (along > tracking.window[index].length && index + 1 < tracking.window.size()) {
      along -= tracking.window[index++].length;
    }
    const auto & segment = tracking.window[index];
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
         map.distance.value_or(nearest.distance) +
         settings_.control_change_weight[0] * square(input.v - previous.v) +
         settings_.control_change_weight[1] * square(input.omega - previous.omega);
}

double MppiCore::rollout(
  const Start & start, VOmega * controls, Pose * states, const Tracking & tracking,
  const Costmap & costmap) const
{
  const double input_weight = settings_.lambda * (1.0 - settings_.alpha);
  Pose state = start.pose;
  Wheels wheels = start.wheels;
  VOmega previous = last_command_;
  Clearance clearance(margin_limit(), start.cost.margin);
  double cost = !std::isfinite(start.cost.collision) && !(start.cost.margin > 0.0) ? no_path : 0.0;
  const double half_track = 0.5 * settings_.track_width;
  const double stopped = 0.5 * wheel_min_speed_;
  const auto reverses = [stopped](double speed, double target) {
      return std::abs(speed) > stopped && speed * target < 0.0;
    };
  auto position = no_detour_zones_.empty() ? RouteMatch{} : match(state, tracking);
  for (int step = 0; step < settings_.prediction_steps; ++step) {
    auto & input = controls[step];
    const double turn = half_track * input.omega;
    const std::array<double, 2> target{input.v - turn, input.v + turn};
    if (wheel_min_speed_ > 0.0 &&
      (reverses(wheels.speed[0], target[0]) || reverses(wheels.speed[1], target[1])))
    {
      // Reversing wheels must decelerate first. This applies to every sampled trajectory.
      input = {};
    }
    double forward_speed = input.v;
    if (start.wheels_modelled) {
      const auto motion = drive(wheels, input, settings_.prediction_step);
      state = advance_midway(state, motion, settings_.prediction_step);
      forward_speed = motion.v;
    } else {
      state = advance(state, input, settings_.prediction_step);
      const double applied_turn = half_track * input.omega;
      wheels.speed = {input.v - applied_turn, input.v + applied_turn};
    }
    states[step] = state;
    const auto map = costmap ? costmap(state) : MapCost{};
    const auto nearest = match(state, tracking);
    if (!no_detour_zones_.empty() && leaves_no_detour_zone(position, nearest)) {
      cost = no_path;
    }
    cost += stage_cost(state, forward_speed, input, previous, tracking, nearest, map) +
      settings_.collision_weight * clearance.cost(map) +
      input_weight * (nominal_[step].v * input.v / settings_.sigma[0] +
      nominal_[step].omega * input.omega / settings_.sigma[1]);
    position = nearest;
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
  return filtered;
}

void MppiCore::reset()
{
  // With a wheel speed floor the plan starts at the slowest forward speed. Around zero input
  // every sample would be raised to that same speed, and their costs would not tell them apart.
  std::fill(nominal_.begin(), nominal_.end(), VOmega{wheel_min_speed_, 0.0});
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
  update_margin(here);
  const auto & goal = route_.back();
  const bool rotate_only = arc_.back() - progress_ <= 2.0 * settings_.xy_goal_tolerance &&
    distance(pose, goal) <= settings_.xy_goal_tolerance;
  if (rotate_only && std::abs(wrap(goal.yaw - pose.yaw)) <= settings_.yaw_goal_tolerance) {
    reset();
    return Solution{{}, true};
  }
  // Start rollouts where the next command will reach the wheels.
  Start start{pose, {}, false, here};
  double progress = progress_;
  if (timing) {
    if (const auto predicted = predict(pose, *timing)) {
      start = *predicted;
      progress = project(start.pose, progress_);
    }
  }
  if (!start.wheels_modelled) {
    const double turn = 0.5 * settings_.track_width * measured.omega;
    start.wheels.speed = {measured.v - turn, measured.v + turn};
  }
  if (costmap) {
    start.cost = costmap(start.pose);
    if (!std::isfinite(here.collision) && !(here.margin > 0.0)) {
      start.cost = here;
    }
  }
  const auto tracking = track(rotate_only, progress);
  const int samples = settings_.samples;
  const int steps = settings_.prediction_steps;
  if (!settings_.reduce_computation) {
    sample_noise();
  }

  // Keep a stop and the previous plan in the population. The other candidates perturb
  // the previous plan or explore new motion over the horizon.
  const int exploiting = std::clamp(
    static_cast<int>((1.0 - settings_.exploration) * samples), 2, samples);
  #pragma omp parallel for schedule(static)
  for (int sample = 0; sample < samples; ++sample) {
    const auto row = static_cast<std::size_t>(sample) * steps;
    for (int step = 0; step < steps; ++step) {
      VOmega input;
      if (sample == 1) {
        input = nominal_[step];
      } else if (sample >= exploiting) {
        input = explore(sample - exploiting, samples - exploiting, step, noise_[row + step]);
      } else if (sample > 1) {
        input = {nominal_[step].v + noise_[row + step].v,
          nominal_[step].omega + noise_[row + step].omega};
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
    calculation_time_ms_ = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    return std::nullopt;
  }

  // MPPI weights the feasible inputs by their trajectory costs.
  double total = 0.0;
  auto optimum = std::vector<VOmega>(steps);
  for (int sample = 0; sample < samples; ++sample) {
    const double weight = std::exp(-(costs_[sample] - *best) / settings_.lambda);
    total += weight;
    const auto * controls = controls_.data() + static_cast<std::size_t>(sample) * steps;
    for (int step = 0; step < steps; ++step) {
      optimum[step].v += weight * controls[step].v;
      optimum[step].omega += weight * controls[step].omega;
    }
  }
  for (auto & input : optimum) {
    input.v /= total;
    input.omega /= total;
  }
  if (settings_.use_sg_filter) {
    optimum.front() = smooth(optimum);
  }
  for (auto & input : optimum) {
    input = limit(input, rotate_only);
  }

  optimal_.resize(steps + 1);
  optimal_.front() = start.pose;
  const auto row = static_cast<std::size_t>(best - costs_.begin()) * steps;
  const double cost = rollout(start, optimum.data(), optimal_.data() + 1, tracking, costmap);
  const bool projected_stop = optimum.front().v == 0.0 && optimum.front().omega == 0.0 &&
    (controls_[row].v != 0.0 || controls_[row].omega != 0.0);
  if (!std::isfinite(cost) || (projected_stop && cost > *best)) {
    // Projection of the weighted mean can lose the movement of a better feasible sample.
    std::copy_n(controls_.begin() + row, steps, optimum.begin());
    std::copy_n(states_.begin() + row, steps, optimal_.begin() + 1);
  }

  last_command_ = optimum.front();
  if (settings_.use_sg_filter) {
    std::rotate(filter_history_.begin(), filter_history_.begin() + 1, filter_history_.end());
    filter_history_.back() = last_command_;
  }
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

double MppiCore::calculation_time_ms() const
{
  return calculation_time_ms_;
}
}  // namespace mppi_unicycle
