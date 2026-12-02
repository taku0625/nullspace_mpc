#include "mppi_unicycle/core.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace mppi_unicycle
{
namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double control_interval = 0.05;

// Runs the control loop on an ideal unicycle until the goal is reached or the time is over.
template<typename Observer>
bool drive(
  MppiCore & controller, Pose & pose, double seconds, const Costmap & costmap, Observer && observe)
{
  VOmega command;
  for (double time = 0.0; time < seconds; time += control_interval) {
    const auto result = controller.solve(pose, command, costmap);
    if (!result) {
      return false;
    }
    if (result->goal_reached) {
      return true;
    }
    command = result->command;
    observe(pose, command);
    pose = advance(pose, command, control_interval);
  }
  return false;
}

double route_error(const std::vector<Pose> & route, const Pose & pose)
{
  double closest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < route.size(); ++i) {
    const double dx = route[i].x - route[i - 1].x, dy = route[i].y - route[i - 1].y;
    const double x = pose.x - route[i - 1].x, y = pose.y - route[i - 1].y;
    const double along = std::clamp((x * dx + y * dy) / (dx * dx + dy * dy), 0.0, 1.0);
    closest = std::min(closest, std::hypot(x - along * dx, y - along * dy));
  }
  return closest;
}

// Collision cost of a robot covered by two circles on its axis, as a costmap inflated around
// obstacle points holds it: lethal up to a distance from a point, then falling to zero.
constexpr double lethal_distance = 0.29;
constexpr double graded_distance = 0.25;

double obstacle_distance(const std::vector<std::array<double, 2>> & points, const Pose & pose)
{
  double closest = std::numeric_limits<double>::infinity();
  for (const double along : {-0.01, 0.22}) {
    const double x = pose.x + along * std::cos(pose.yaw), y = pose.y + along * std::sin(pose.yaw);
    for (const auto & point : points) {
      closest = std::min(closest, std::hypot(x - point[0], y - point[1]));
    }
  }
  return closest;
}

Costmap obstacle_costmap(std::vector<std::array<double, 2>> points)
{
  return [points = std::move(points)](const Pose & pose) {
           const double distance = obstacle_distance(points, pose);
           MapCost cost;
           if (distance <= lethal_distance) {
             cost.collision = std::numeric_limits<double>::infinity();
           } else if (distance < lethal_distance + graded_distance) {
             cost.collision = 0.98 * (1.0 - (distance - lethal_distance) / graded_distance);
           }
           return cost;
         };
}

// The costmap that Misachiya's obstacle_costmap publishes, as the node reads it: cells of
// 0.05 m that are looked up under two points of the body. A cell that the body would touch an
// obstacle from is lethal. The cells of the margin around it tell how deep in the margin they
// lie, which is interpolated between the cells, and the cost falls to zero beyond the margin.
constexpr double cell_size = 0.05;
constexpr double contact_distance = 0.19 + 0.7071 * cell_size;
constexpr double margin_width = 0.10;

double cell_distance(const std::vector<std::array<double, 2>> & points, long column, long row)
{
  double closest = std::numeric_limits<double>::infinity();
  for (const auto & point : points) {
    closest = std::min(
      closest, std::hypot(
        (column + 0.5) * cell_size - point[0], (row + 0.5) * cell_size - point[1]));
  }
  return closest;
}

// Depth of a cell in the margin as the occupancy grid holds it in its levels 101 to 127.
double cell_depth(const std::vector<std::array<double, 2>> & points, long column, long row)
{
  const double beyond = cell_distance(points, column, row) - contact_distance;
  if (beyond <= 0.0) {
    return 1.0;
  }
  return beyond > margin_width ? 0.0 :
         (1.0 + std::round(26.0 * (1.0 - beyond / margin_width))) / 27.0;
}

Costmap margin_costmap(std::vector<std::array<double, 2>> points)
{
  return [points = std::move(points)](const Pose & pose) {
           MapCost cost;
           bool lethal = false;
           for (const double along : {-0.01, 0.22}) {
             const double x = pose.x + along * std::cos(pose.yaw);
             const double y = pose.y + along * std::sin(pose.yaw);
             const double distance = cell_distance(
               points, std::lround(std::floor(x / cell_size)),
               std::lround(std::floor(y / cell_size)));
             if (distance <= contact_distance) {
               lethal = true;
               continue;
             }
             const double u = x / cell_size - 0.5, v = y / cell_size - 0.5;
             const long column = std::lround(std::floor(u)), row = std::lround(std::floor(v));
             const double right = u - column, up = v - row;
             const double depth =
               (1.0 - right) * (1.0 - up) * cell_depth(points, column, row) +
               right * (1.0 - up) * cell_depth(points, column + 1, row) +
               (1.0 - right) * up * cell_depth(points, column, row + 1) +
               right * up * cell_depth(points, column + 1, row + 1);
             // A position lies in the margin where the interpolated depth is above half of
             // the smallest depth of a cell.
             const double beyond = distance - contact_distance - margin_width;
             if (beyond <= 0.0 || depth > 0.5 / 27.0) {
               cost.margin = std::max({cost.margin, depth, 0.5 / 27.0});
             } else if (beyond < graded_distance) {
               cost.collision = std::max(cost.collision, 0.98 * (1.0 - beyond / graded_distance));
             }
           }
           if (lethal) {
             cost.margin = 0.0;
           }
           if (lethal || cost.margin > 0.0) {
             cost.collision = std::numeric_limits<double>::infinity();
           }
           return cost;
         };
}

// The costmap that Misachiya's obstacle_costmap publishes now: the cells within the radius of
// a body circle and the margin of an obstacle point all tell their depth, from the edge to the
// point, so that a robot that came to stand anywhere in there can leave. No cell is lethal.
Costmap clearance_costmap(std::vector<std::array<double, 2>> points)
{
  constexpr double kept = 0.1875 + 0.7071 * cell_size + margin_width;
  const auto cell = [](const std::vector<std::array<double, 2>> & points, long column, long row) {
      const double distance = cell_distance(points, column, row);
      if (distance <= kept) {
        return std::rint(101.0 + 26.0 * (kept - distance) / kept);
      }
      return distance < kept + graded_distance ?
             std::rint(1.0 + 97.0 * (kept + graded_distance - distance) / graded_distance) : 0.0;
    };
  return [points = std::move(points), cell](const Pose & pose) {
           MapCost cost;
           for (const double along : {-0.01, 0.22}) {
             const double x = pose.x + along * std::cos(pose.yaw);
             const double y = pose.y + along * std::sin(pose.yaw);
             const long column = std::lround(std::floor(x / cell_size));
             const long row = std::lround(std::floor(y / cell_size));
             const double here = cell(points, column, row);
             // The depth is interpolated between the cell and the three next to it on the side
             // of the position.
             const double right = x / cell_size - column - 0.5, up = y / cell_size - row - 0.5;
             const long beside = column + (right >= 0.0 ? 1 : -1), above = row + (up >= 0.0 ? 1 : -1);
             const auto depth = [&](long c, long r) {
                 const double value = cell(points, c, r);
                 return value > 100.0 ? (value - 100.0) / 27.0 : 0.0;
               };
             const double a = std::abs(right), b = std::abs(up);
             const double interpolated = (1.0 - a) * (1.0 - b) * depth(column, row) +
               a * (1.0 - b) * depth(beside, row) + (1.0 - a) * b * depth(column, above) +
               a * b * depth(beside, above);
             if (here > 100.0 || interpolated > 0.5 / 27.0) {
               cost.margin = std::max({cost.margin, std::min(interpolated, 1.0), 0.5 / 27.0});
             } else {
               cost.collision = std::max(cost.collision, here / 100.0);
             }
           }
           if (cost.margin > 0.0) {
             cost.collision = std::numeric_limits<double>::infinity();
           }
           return cost;
         };
}

std::vector<Pose> straight_route(double length)
{
  std::vector<Pose> route;
  for (int i = 0; 0.04 * i <= length + 1e-9; ++i) {
    route.push_back({0.04 * i, 0.0, 0.0});
  }
  return route;
}

// A drive that responds like the Misachiya chassis. The host limits the acceleration of both
// wheels by one ratio, the ESC of each wheel limits it again, and the wheel speed lags behind.
// Localization delivers each pose late and at half the rate of the control loop.
struct SlowDrive
{
  static constexpr double host_accel = 0.264;  // m/s^2 of the wheel tangential speed, 28 RPM/s
  static constexpr double lag = 0.15;
  static constexpr double transport = 0.05;  // From a sent command to the host input.
  static constexpr double compute = 0.01;  // From the start of a solve to the sent command.
  static constexpr double command_timeout = 0.30;
  static constexpr double pose_period = 0.10;
  static constexpr double pose_latency = 0.05;
  static constexpr double half_track = 0.14;

  struct Observation
  {
    double time;
    Pose pose;
    VOmega velocity;
  };

  // The ESCs take one limit for a wheel that speeds up and one for a wheel that slows down.
  SlowDrive(const Pose & start, double esc_accel, double esc_decel)
  : esc_accel(esc_accel), esc_decel(esc_decel), pose(start), observations{{0.0, start, {}}}
  {
  }

  VOmega velocity() const
  {
    return {0.5 * (wheel[0] + wheel[1]), (wheel[1] - wheel[0]) / (2.0 * half_track)};
  }

  void send(const VOmega & command, double at)
  {
    sent.push_back({at, command});
  }

  void step(double dt)
  {
    while (sent.size() > 1 && sent[1].first + transport <= time) {
      sent.pop_front();
    }
    VOmega command;
    if (!sent.empty() && sent.front().first + transport <= time &&
      time < sent.front().first + transport + command_timeout)
    {
      command = sent.front().second;
    }
    const std::array<double, 2> target{
      command.v - half_track * command.omega, command.v + half_track * command.omega};
    const double slew = std::max({1.0, std::abs(target[0] - host[0]) / (host_accel * dt),
        std::abs(target[1] - host[1]) / (host_accel * dt)});
    for (std::size_t i = 0; i < target.size(); ++i) {
      host[i] += (target[i] - host[i]) / slew;
      const double limit = std::abs(host[i]) < std::abs(reference[i]) ? esc_decel : esc_accel;
      reference[i] += std::clamp(host[i] - reference[i], -limit * dt, limit * dt);
      wheel[i] += (reference[i] - wheel[i]) * (1.0 - std::exp(-dt / lag));
    }
    const auto motion = velocity();
    const double heading = pose.yaw + 0.5 * dt * motion.omega;
    pose = {pose.x + dt * motion.v * std::cos(heading), pose.y + dt * motion.v * std::sin(heading),
      wrap(pose.yaw + dt * motion.omega)};
    time += dt;
    if (time + 1e-9 >= observations.back().time + pose_period) {
      observations.push_back({time, pose, motion});
      if (observations.size() > 8) {
        observations.pop_front();
      }
    }
  }

  // The newest pose that localization has delivered by now.
  Observation observed() const
  {
    auto latest = observations.front();
    for (const auto & observation : observations) {
      if (observation.time + latency <= time + 1e-9) {
        latest = observation;
      }
    }
    return latest;
  }

  double esc_accel, esc_decel;
  double latency{pose_latency};
  double time{};
  Pose pose;
  std::array<double, 2> host{}, reference{}, wheel{};
  std::deque<std::pair<double, VOmega>> sent;
  std::deque<Observation> observations;
};

struct Weave
{
  bool completed{};
  double heading_rms{};
  double yaw_rate_rms{};
  double command_lead{};  // Largest difference between the commanded and the actual yaw rate.
  int stops{};  // Times the controller stopped the robot to turn in place.
};

// Follows a straight route for 26 s from 0.1 m beside it and measures the motion after 6 s.
Weave follow_straight_route(
  Settings settings, double esc_accel, bool compensate, double esc_decel = 0.0)
{
  settings.wheel_speed_limit = 0.2827;
  MppiCore controller(settings);
  std::vector<Pose> route;
  for (int i = 0; i <= 200; ++i) {
    route.push_back({0.04 * i, 0.0, 0.0});
  }
  controller.set_route(route);
  SlowDrive drive({0.0, 0.10, 0.0}, esc_accel, esc_decel > 0.0 ? esc_decel : esc_accel);
  Weave weave;
  double heading = 0.0, yaw_rate = 0.0;
  int measured = 0;
  bool moving = false;
  for (int tick = 0; tick < 520; ++tick) {
    const auto observed = drive.observed();
    const double command_time = drive.time + SlowDrive::compute;
    const auto result = compensate ?
      controller.solve(observed.pose, observed.velocity, {}, Timing{observed.time, command_time}) :
      controller.solve(observed.pose, observed.velocity, {});
    if (!result || result->goal_reached) {
      return weave;
    }
    const auto & command = result->command;
    controller.command_sent(command, command_time);
    drive.send(command, command_time);
    weave.stops += moving && command.v == 0.0;
    moving = command.v > 0.0;
    for (int i = 0; i < 50; ++i) {
      drive.step(0.001);
      if (drive.time >= 6.0) {
        const double actual = drive.velocity().omega;
        heading += drive.pose.yaw * drive.pose.yaw;
        yaw_rate += actual * actual;
        weave.command_lead = std::max(weave.command_lead, std::abs(command.omega - actual));
        ++measured;
      }
    }
  }
  weave.completed = true;
  weave.heading_rms = std::sqrt(heading / measured);
  weave.yaw_rate_rms = std::sqrt(yaw_rate / measured);
  return weave;
}

TEST(UnicycleMppi, AdvancesInBodyHeadingAndWrapsYaw)
{
  const Pose pose{1.0, 2.0, pi / 2.0};
  const auto next = advance(pose, {0.4, pi}, 0.5);
  EXPECT_NEAR(next.x, 1.0, 1e-9);
  EXPECT_NEAR(next.y, 2.2, 1e-9);
  EXPECT_NEAR(std::abs(next.yaw), pi, 1e-9);
}

TEST(UnicycleMppi, ComputesSavitzkyGolayWeights)
{
  const auto quadratic = savitzky_golay_coefficients(2, 2);
  const std::vector<double> expected{-3.0 / 35, 12.0 / 35, 17.0 / 35, 12.0 / 35, -3.0 / 35};
  ASSERT_EQ(quadratic.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(quadratic[i], expected[i], 1e-12);
  }

  // A polynomial through every sample returns the center sample.
  const auto exact = savitzky_golay_coefficients(2, 4);
  EXPECT_NEAR(exact[2], 1.0, 1e-9);
  EXPECT_NEAR(exact[0], 0.0, 1e-9);

  double sum = 0.0;
  for (const double weight : savitzky_golay_coefficients(4, 6)) {
    sum += weight;
  }
  EXPECT_NEAR(sum, 1.0, 1e-9);
  EXPECT_THROW(savitzky_golay_coefficients(0, 0), std::invalid_argument);
  EXPECT_THROW(savitzky_golay_coefficients(2, 5), std::invalid_argument);
}

TEST(UnicycleMppi, FollowsACurvedRouteAndTurnsToTheGoalYaw)
{
  const Settings settings;
  MppiCore controller(settings);
  const std::vector<Pose> route{{0.0, 0.0, 0.0}, {0.2, 0.0, 0.0}, {0.4, 0.0, 0.0},
    {0.60, 0.12, 0.60}, {0.80, 0.27, 0.70}, {0.95, 0.39, 0.80}};
  controller.set_route(route);
  Pose pose;
  double worst = 0.0;
  bool within_limits = true;
  EXPECT_TRUE(drive(controller, pose, 20.0, {}, [&](const Pose & at, const VOmega & input) {
      worst = std::max(worst, route_error(route, at));
      within_limits = within_limits && input.v >= 0.0 &&
      input.v <= settings.max_linear_speed &&
      std::abs(input.omega) <= settings.max_angular_speed;
    }));
  EXPECT_TRUE(within_limits);
  EXPECT_LT(worst, 0.06);
  EXPECT_LE(distance(pose, route.back()), settings.xy_goal_tolerance);
  EXPECT_LE(std::abs(wrap(pose.yaw - route.back().yaw)), settings.yaw_goal_tolerance);
}

TEST(UnicycleMppi, TurnsAtACornerRecordedAsATurnInPlace)
{
  MppiCore controller(Settings{});
  std::vector<Pose> route;
  for (int i = 0; i <= 15; ++i) {
    route.push_back({0.04 * i, 0.0, 0.0});
  }
  for (int i = 1; i <= 15; ++i) {
    route.push_back({0.6, 0.04 * i, pi / 2.0});
  }
  controller.set_route(route);
  Pose pose;
  double worst = 0.0;
  EXPECT_TRUE(drive(controller, pose, 25.0, {}, [&](const Pose & at, const VOmega &) {
      worst = std::max(worst, route_error(route, at));
    }));
  EXPECT_LT(worst, 0.09);
  EXPECT_NEAR(pose.x, 0.6, 0.05);
}

TEST(UnicycleMppi, LimitsForwardSpeedAndBothWheels)
{
  Settings settings;
  settings.track_width = 0.30;
  settings.wheel_speed_limit = 0.12;
  settings.wheel_speed_floor = 0.0;
  MppiCore controller(settings);
  controller.set_route({{}, {1.0, 0.3, 0.0}});
  Pose pose;
  double fastest_wheel = 0.0;
  drive(controller, pose, 4.0, {}, [&](const Pose &, const VOmega & input) {
      fastest_wheel = std::max(
        fastest_wheel, input.v + 0.5 * settings.track_width * std::abs(input.omega));
    });
  EXPECT_GT(pose.x, 0.2);
  EXPECT_GT(fastest_wheel, 0.08);
  EXPECT_LE(fastest_wheel, 0.12 + 1e-9);
}

TEST(UnicycleMppi, AlignsAndDrivesWithTheNegotiatedWheelSpeedFloor)
{
  const Settings settings;
  const double floor = 0.0754;
  const double half_track = 0.5 * settings.track_width;
  MppiCore controller(settings);
  EXPECT_FALSE(controller.set_wheel_speed_limits(0.25, 0.30));
  ASSERT_TRUE(controller.set_wheel_speed_limits(floor, 0.28));
  controller.set_route({{}, {1.5, 0.0, 0.0}});
  const auto turn = controller.solve({0.0, 0.0, -1.5}, {}, {});
  ASSERT_TRUE(turn);
  EXPECT_DOUBLE_EQ(turn->command.v, 0.0);
  EXPECT_GE(half_track * turn->command.omega, floor - 1e-9);
  const auto aligning = controller.solve({0.0, 0.0, -0.55}, {}, {});
  ASSERT_TRUE(aligning);
  EXPECT_DOUBLE_EQ(aligning->command.v, 0.0);
  EXPECT_GT(aligning->command.omega, 0.0);

  // Once aligned, both wheels stay between the floor and the limit all the way to the goal.
  Pose pose{0.0, 0.0, -0.15};
  bool supported = true;
  EXPECT_TRUE(drive(controller, pose, 20.0, {}, [&](const Pose &, const VOmega & input) {
      const double turn_speed = half_track * std::abs(input.omega);
      supported = supported && (input.v == 0.0 ?
      input.omega == 0.0 || turn_speed >= floor - 1e-9 :
      input.v - turn_speed >= floor - 1e-9 && input.v + turn_speed <= 0.28 + 1e-9);
    }));
  EXPECT_TRUE(supported);
}

TEST(UnicycleMppi, StartsAndReversesWheelsOnlyFromRestByDefault)
{
  Settings settings;
  settings.wheel_speed_limit = 0.28;
  ASSERT_GT(settings.wheel_speed_floor, 0.0754);  // Above the 8 RPM start speed of the ESCs.
  const double half_track = 0.5 * settings.track_width;
  std::vector<Pose> route;
  for (int i = 0; i <= 15; ++i) {
    route.push_back({0.04 * i, 0.0, 0.0});
  }
  for (int i = 1; i <= 15; ++i) {
    route.push_back({0.6, 0.04 * i, pi / 2.0});
  }

  // The heading errors are corrected while driving, by a turn in place, and by a turn back.
  for (const double heading : {0.0, -0.6, -1.5, 3.0}) {
    MppiCore controller(settings);
    controller.set_route(route);
    Pose pose{0.0, 0.0, heading};
    enum class Motion {stop, turn, drive};
    Motion previous = Motion::stop;
    bool supported = true, together = true;
    int turns = 0;
    VOmega first;
    bool started = false;
    EXPECT_TRUE(drive(controller, pose, 40.0, {}, [&](const Pose &, const VOmega & input) {
        const double turn_speed = half_track * std::abs(input.omega);
        const Motion motion = input.v > 0.0 ? Motion::drive :
        input.omega != 0.0 ? Motion::turn : Motion::stop;
        // A turning wheel never runs slower than the floor.
        supported = supported && (motion == Motion::stop ||
        (motion == Motion::turn ? turn_speed >= settings.wheel_speed_floor - 1e-9 :
        input.v - turn_speed >= settings.wheel_speed_floor - 1e-9));
        // Driving and turning in place are separated by a stop of both wheels.
        together = together && (motion == previous || motion == Motion::stop ||
        previous == Motion::stop);
        turns += motion == Motion::turn && previous != Motion::turn;
        previous = motion;
        if (!started) {
          first = input;
          started = true;
        }
      }));
    EXPECT_TRUE(supported);
    EXPECT_TRUE(together);
    if (std::abs(heading) < pi / 4.0) {
      // Both wheels start forward at the floor or faster with the first command.
      EXPECT_GE(first.v - half_track * std::abs(first.omega), settings.wheel_speed_floor - 1e-9);
      EXPECT_EQ(turns, 1);  // Only the corner needs a turn in place.
    } else {
      EXPECT_EQ(first.v, 0.0);
      EXPECT_GT(first.omega * -heading, 0.0);
      EXPECT_EQ(turns, 2);
    }
    EXPECT_NEAR(pose.x, 0.6, 0.06);
  }

  Settings invalid = settings;
  invalid.wheel_speed_floor = 0.25;  // Faster than max_linear_speed.
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
  invalid = settings;
  invalid.max_angular_speed = 0.4;  // Too slow to turn in place with both wheels at the floor.
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
}

TEST(UnicycleMppi, CorrectsALargeHeadingErrorWhileDrivingWithoutAFloor)
{
  Settings settings;
  settings.wheel_speed_limit = 0.28;
  settings.wheel_speed_floor = 0.0;
  const double old_floor = 0.0754;
  MppiCore controller(settings);

  // The inner wheel then runs slower than the floor would allow.
  controller.set_route({{}, {1.5, 0.0, 0.0}});
  Pose pose{0.0, 0.0, -0.55};
  bool curved = false;
  double fastest_wheel = 0.0;
  drive(controller, pose, 4.0, {}, [&](const Pose &, const VOmega & input) {
      const double turn_speed = 0.5 * settings.track_width * std::abs(input.omega);
      curved = curved ||
      (input.v > 0.0 && input.omega > 0.0 && input.v - turn_speed < old_floor);
      fastest_wheel = std::max(fastest_wheel, input.v + turn_speed);
    });
  EXPECT_TRUE(curved);
  EXPECT_LE(fastest_wheel, 0.28 + 1e-9);
  EXPECT_GT(pose.x, 0.2);
  EXPECT_LT(std::abs(pose.yaw), 0.2);
}

TEST(UnicycleMppi, AlignsAtGoalAndReturnsZeroAfterReachingIt)
{
  const Settings settings;
  MppiCore controller(settings);
  controller.set_route({{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}});
  Pose pose;
  bool stationary = true;
  double fastest_turn = 0.0;
  EXPECT_TRUE(drive(controller, pose, 10.0, {}, [&](const Pose &, const VOmega & input) {
      stationary = stationary && input.v == 0.0;
      fastest_turn = std::max(fastest_turn, input.omega);
    }));
  EXPECT_TRUE(stationary);
  EXPECT_GT(fastest_turn, 0.2);
  EXPECT_LE(std::abs(wrap(pose.yaw - 1.0)), settings.yaw_goal_tolerance);

  const auto reached = controller.solve({0.0, 0.0, 1.0}, {}, {});
  ASSERT_TRUE(reached);
  EXPECT_TRUE(reached->goal_reached);
  EXPECT_EQ(reached->command.v, 0.0);
  EXPECT_EQ(reached->command.omega, 0.0);
}

TEST(UnicycleMppi, RejectsInvalidSettingsAndAnEmptyOrBlockedRoute)
{
  Settings invalid;
  invalid.sigma[0] = 0.0;
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
  invalid = Settings{};
  invalid.exploration = 1.5;
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
  invalid = Settings{};
  invalid.alpha = -0.1;
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
  invalid = Settings{};
  invalid.sg_filter_half_window_size = invalid.prediction_steps;
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
  invalid.use_sg_filter = false;
  EXPECT_NO_THROW(MppiCore{invalid});

  invalid = Settings{};
  invalid.actuator_dead_time = -0.1;
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
  invalid = Settings{};
  invalid.wheel_accel_limit = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
  invalid = Settings{};
  invalid.wheel_decel_limit = -0.2;
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);
  invalid = Settings{};
  invalid.command_timeout = 0.0;
  EXPECT_THROW(MppiCore{invalid}, std::invalid_argument);

  MppiCore controller(Settings{});
  EXPECT_FALSE(controller.solve({}, {}, {}));
  controller.set_route({{}, {1.0, 0.0, 0.0}});
  EXPECT_FALSE(controller.solve({0.1, 0.0, 0.0}, {}, [](const Pose &) {
      return MapCost{std::numeric_limits<double>::infinity(), {}};
    }));
  // The rejected samples stay available with the pose they started from.
  ASSERT_EQ(controller.optimal_trajectory().size(), 1u);
  EXPECT_EQ(controller.optimal_trajectory().front().x, 0.1);
  EXPECT_TRUE(std::none_of(controller.sample_costs().begin(), controller.sample_costs().end(),
    [](double cost) {return std::isfinite(cost);}));
  EXPECT_TRUE(controller.elite_trajectories(10).empty());
}

TEST(UnicycleMppi, KeepsPathOrderAtARevisitedStart)
{
  MppiCore controller(Settings{});
  const Pose start{};
  controller.set_route({start, {1.0, 0.0, 0.0}, {1.0, 0.5, pi}, {0.0, 0.0, pi}});
  const Costmap near_the_route = [](const Pose &) {return MapCost{0.0, 0.02};};
  const auto first = controller.solve(start, {}, near_the_route);
  ASSERT_TRUE(first);
  EXPECT_FALSE(first->goal_reached);

  // The goal lies at the start. The first leg is followed before the way back.
  Pose pose = start;
  EXPECT_FALSE(drive(controller, pose, 3.0, near_the_route, [](const Pose &, const VOmega &) {}));
  EXPECT_GT(pose.x, 0.3);
  EXPECT_LT(std::abs(pose.y), 0.05);
}

TEST(UnicycleMppi, PredictsTrajectoriesForVisualization)
{
  Settings settings;
  settings.wheel_speed_floor = 0.0;  // The robot may stand still in front of the wall.
  MppiCore controller(settings);
  EXPECT_TRUE(controller.optimal_trajectory().empty());
  EXPECT_TRUE(controller.elite_trajectories(10).empty());
  controller.set_route({{}, {1.5, 0.0, 0.0}});

  // The robot points at lethal cells left of the route.
  const Costmap wall = [](const Pose & pose) {
      return MapCost{pose.y > 0.01 ? std::numeric_limits<double>::infinity() : 0.0, {}};
    };
  const Pose pose{0.1, 0.0, 0.5};
  ASSERT_TRUE(controller.solve(pose, {}, wall));
  const auto & optimal = controller.optimal_trajectory();
  ASSERT_EQ(optimal.size(), static_cast<std::size_t>(settings.prediction_steps + 1));
  EXPECT_EQ(optimal.front().x, pose.x);
  EXPECT_EQ(optimal.front().y, pose.y);
  EXPECT_LE(optimal.back().y, 0.01);
  EXPECT_GE(controller.calculation_time_ms(), 0.0);

  const auto elite = controller.elite_trajectories(20);
  ASSERT_EQ(elite.size(), 20u);
  for (const auto & trajectory : elite) {
    ASSERT_EQ(trajectory.size(), static_cast<std::size_t>(settings.prediction_steps));
    for (const auto & state : trajectory) {
      EXPECT_LE(state.y, 0.01);
    }
  }
  // Only the collision-free share of the samples is returned.
  const auto feasible = controller.elite_trajectories(10 * settings.samples).size();
  EXPECT_GT(feasible, 20u);
  EXPECT_LT(feasible, static_cast<std::size_t>(settings.samples));

  // Every sample is available with its cost, the rejected ones included.
  const auto & costs = controller.sample_costs();
  const auto & states = controller.sampled_states();
  ASSERT_EQ(costs.size(), static_cast<std::size_t>(settings.samples));
  ASSERT_EQ(states.size(), costs.size() * settings.prediction_steps);
  std::size_t finite = 0;
  for (std::size_t sample = 0; sample < costs.size(); ++sample) {
    const auto row = states.begin() + sample * settings.prediction_steps;
    const bool hits = std::any_of(row, row + settings.prediction_steps,
        [](const Pose & state) {return state.y > 0.01;});
    EXPECT_EQ(std::isfinite(costs[sample]), !hits);
    finite += std::isfinite(costs[sample]);
  }
  EXPECT_EQ(finite, feasible);

  // Nothing is predicted once the goal is reached.
  controller.set_route({{}, {0.05, 0.0, 0.0}});
  const auto reached = controller.solve({0.05, 0.0, 0.0}, {}, {});
  ASSERT_TRUE(reached);
  EXPECT_TRUE(reached->goal_reached);
  EXPECT_TRUE(controller.optimal_trajectory().empty());
  EXPECT_TRUE(controller.elite_trajectories(10).empty());
}

TEST(UnicycleMppi, DetoursAroundAnObstacleOnTheRoute)
{
  for (const double across : {0.0, 0.15, -0.2}) {
    SCOPED_TRACE(across);
    MppiCore controller(Settings{});
    const auto route = straight_route(5.0);
    controller.set_route(route);
    const std::vector<std::array<double, 2>> obstacle{{2.0, across}};
    const auto costmap = obstacle_costmap(obstacle);

    Pose pose;
    double closest = std::numeric_limits<double>::infinity(), widest = 0.0;
    int stops = 0;
    bool moving = false, detoured = false;
    EXPECT_TRUE(drive(controller, pose, 90.0, costmap, [&](const Pose & at, const VOmega & command) {
        closest = std::min(closest, obstacle_distance(obstacle, at));
        widest = std::abs(at.y) > std::abs(widest) ? at.y : widest;
        stops += moving && command.v == 0.0;
        moving = command.v > 0.0;
        detoured = detoured || !controller.detour().empty();
      }));
    EXPECT_LT(distance(pose, route.back()), 0.11);
    EXPECT_TRUE(detoured);
    // The robot passes outside the graded cost, on the side that takes the smaller offset.
    EXPECT_GT(closest, lethal_distance + graded_distance - 0.03);
    EXPECT_LT(std::abs(widest), lethal_distance + graded_distance + std::abs(across) + 0.08);
    if (across != 0.0) {
      EXPECT_LT(widest * across, 0.0);
    }
    EXPECT_EQ(stops, 0);
    // The route is followed as recorded again behind the obstacle.
    EXPECT_TRUE(controller.detour().empty());
  }
}

TEST(UnicycleMppi, RepairsTheSearchForADetourInsteadOfStartingItAnew)
{
  struct Work
  {
    std::size_t first{};  // Nodes the first search of the detour worked out.
    std::vector<std::size_t> later;  // The same for every solve after it with a search.
    double mean() const
    {
      double sum = 0.0;
      for (const auto count : later) {
        sum += static_cast<double>(count);
      }
      return sum / static_cast<double>(later.size());
    }
  };
  const auto pass = [](double scatter) {
      MppiCore controller(Settings{});
      controller.set_route(straight_route(5.0));
      EXPECT_EQ(controller.detour_expansions(), 0u);
      Work work;
      Pose pose;
      VOmega command;
      bool searched = false;
      for (int tick = 0; tick < 1600; ++tick) {
        const auto result = controller.solve(
          pose, command, obstacle_costmap({{2.0, scatter * (tick % 3 - 1)}}));
        EXPECT_TRUE(result);
        if (!result || result->goal_reached) {
          break;
        }
        if (!searched) {
          searched = true;
          work.first = controller.detour_expansions();
        } else if (!controller.detour().empty()) {
          work.later.push_back(controller.detour_expansions());
        }
        command = result->command;
        pose = advance(pose, command, control_interval);
      }
      EXPECT_GT(pose.x, 4.8);
      // Behind the obstacle the route is followed as recorded, and nothing is searched.
      EXPECT_TRUE(controller.detour().empty());
      EXPECT_EQ(controller.detour_expansions(), 0u);
      return work;
    };

  // While the obstacle stays where it is, most solves find the costs they need in place.
  const auto still = pass(0.0);
  EXPECT_GT(still.first, 300u);
  ASSERT_GT(still.later.size(), 200u);
  EXPECT_GT(
    std::count(still.later.begin(), still.later.end(), 0u),
    static_cast<long>(still.later.size() * 8 / 10));
  EXPECT_LT(still.mean(), 0.05 * static_cast<double>(still.first));
  // An obstacle that is seen a few centimetres to either side in turn changes the costs
  // around it in every solve. Repairing them is still less than half the work of a new
  // search.
  const auto scattered = pass(0.04);
  EXPECT_GT(scattered.first, 300u);
  ASSERT_GT(scattered.later.size(), 200u);
  EXPECT_LT(scattered.mean(), 0.5 * static_cast<double>(scattered.first));
}

TEST(UnicycleMppi, KeepsTheSideOfADetourWhileTheObstacleMoves)
{
  MppiCore controller(Settings{});
  controller.set_route(straight_route(5.0));
  Pose pose;
  VOmega command;
  int side = 0, changes = 0;
  for (int tick = 0; tick < 1600; ++tick) {
    // The obstacle is seen a few centimetres to either side of the route in turn.
    const double across = 0.04 * (tick % 3 - 1);
    const auto result = controller.solve(pose, command, obstacle_costmap({{2.0, across}}));
    ASSERT_TRUE(result);
    if (result->goal_reached) {
      break;
    }
    double widest = 0.0;
    for (const auto & point : controller.detour()) {
      widest = std::abs(point.y) > std::abs(widest) ? point.y : widest;
    }
    const int now = widest > 0.0 ? 1 : widest < 0.0 ? -1 : 0;
    changes += side != 0 && now != 0 && now != side;
    side = now != 0 ? now : side;
    command = result->command;
    pose = advance(pose, command, control_interval);
  }
  EXPECT_NE(side, 0);
  EXPECT_EQ(changes, 0);
  EXPECT_GT(pose.x, 4.8);
}

TEST(UnicycleMppi, PassesThroughAGapAndAroundOneThatIsTooNarrow)
{
  struct Case
  {
    double half_gap;
    bool through;
  };
  for (const auto & [half_gap, through] : {Case{0.50, true}, Case{0.36, false}}) {
    SCOPED_TRACE(half_gap);
    MppiCore controller(Settings{});
    const auto route = straight_route(5.0);
    controller.set_route(route);
    const std::vector<std::array<double, 2>> posts{{2.0, half_gap}, {2.0, -half_gap}};
    const auto costmap = obstacle_costmap(posts);
    Pose pose;
    double closest = std::numeric_limits<double>::infinity(), widest = 0.0;
    EXPECT_TRUE(drive(controller, pose, 120.0, costmap, [&](const Pose & at, const VOmega &) {
        closest = std::min(closest, obstacle_distance(posts, at));
        widest = std::max(widest, std::abs(at.y));
      }));
    EXPECT_GT(closest, lethal_distance);
    if (through) {
      EXPECT_LT(widest, 0.08);
    } else {
      EXPECT_GT(widest, half_gap + lethal_distance);
    }
  }
}

TEST(UnicycleMppi, KeepsADetourOnTheSideOfAWallTheRobotIsOn)
{
  // Two walls beside the route leave a gap that is too narrow, so the robot passes outside
  // the nearer one. Near the end of that wall the route is closer through the gap, but from
  // there the gap lies behind the wall.
  const double near_wall = 0.33;
  std::vector<std::array<double, 2>> walls;
  for (int i = 0; i <= 40; ++i) {
    walls.push_back({1.5 + 0.05 * i, near_wall});
    walls.push_back({1.5 + 0.05 * i, -0.41});
  }
  const auto costmap = obstacle_costmap(walls);
  MppiCore controller(Settings{});
  const auto route = straight_route(5.0);
  controller.set_route(route);
  Pose pose;
  double closest = std::numeric_limits<double>::infinity(), widest = 0.0;
  bool crossed = false;
  EXPECT_TRUE(drive(controller, pose, 150.0, costmap, [&](const Pose & at, const VOmega &) {
      closest = std::min(closest, obstacle_distance(walls, at));
      widest = std::max(widest, at.y);
      // Beside the wall, the detour stays on the side of the robot.
      for (const auto & point : controller.detour()) {
        crossed = crossed ||
        (at.x > 1.5 && at.x < 3.5 && at.y > near_wall && point.x > 1.5 && point.x < 3.5 &&
        point.y < near_wall);
      }
    }));
  EXPECT_FALSE(crossed);
  EXPECT_GT(closest, lethal_distance);
  EXPECT_GT(widest, near_wall + lethal_distance);
  EXPECT_LT(distance(pose, route.back()), 0.11);
}

TEST(UnicycleMppi, StepsSidewaysAroundAnObstacleRightInFrontOfIt)
{
  // The obstacle stands so close that no ramp from the robot keeps clear of it.
  const std::vector<std::array<double, 2>> obstacle{{0.6, 0.0}};
  const auto costmap = obstacle_costmap(obstacle);
  MppiCore controller(Settings{});
  const auto route = straight_route(5.0);
  controller.set_route(route);
  Pose pose;
  ASSERT_TRUE(std::isfinite(costmap(pose).collision));
  const auto first = controller.solve(pose, {}, costmap);
  ASSERT_TRUE(first);
  // The way leaves the route sideways from where the robot stands, and leads on beside the
  // obstacle from there. The robot turns in place to follow it.
  const auto start = controller.detour();
  ASSERT_GT(start.size(), 6u);
  EXPECT_EQ(start[0].x, pose.x);
  EXPECT_EQ(start[0].y, pose.y);
  std::size_t sideways = 0;
  while (sideways + 1 < start.size() && start[sideways + 1].x == start[0].x) {
    ++sideways;
    EXPECT_NEAR(std::abs(start[sideways].y), 0.05 * sideways, 1e-9);
  }
  EXPECT_GE(sideways, 3u);
  for (std::size_t i = sideways + 1; i < start.size(); ++i) {
    EXPECT_NEAR(start[i].x - start[i - 1].x, 0.1, 1e-9);
    EXPECT_LE(std::abs(start[i].y - start[i - 1].y), 0.05 + 1e-9);
    EXPECT_TRUE(std::isfinite(costmap(start[i]).collision));
  }
  EXPECT_EQ(start.back().y, 0.0);
  EXPECT_EQ(first->command.v, 0.0);
  EXPECT_NE(first->command.omega, 0.0);

  double closest = obstacle_distance(obstacle, pose), widest = 0.0;
  const double nearest_start = closest;
  EXPECT_TRUE(drive(controller, pose, 90.0, costmap, [&](const Pose & at, const VOmega & command) {
      closest = std::min(closest, obstacle_distance(obstacle, at));
      widest = std::max(widest, std::abs(at.y));
      EXPECT_GE(command.v, 0.0);
    }));
  // The robot comes no closer to the obstacle than it was, and passes outside its cost.
  EXPECT_GT(closest, nearest_start - 0.01);
  EXPECT_GT(widest, lethal_distance + graded_distance - 0.03);
  EXPECT_LT(widest, lethal_distance + graded_distance + 0.08);
  EXPECT_LT(distance(pose, route.back()), 0.11);
  EXPECT_TRUE(controller.detour().empty());
}

TEST(UnicycleMppi, PassesAnObstacleOnTheWayToABlockedRoute)
{
  // An obstacle on the route and, behind it, a wall across the route that is wider than the
  // largest detour. No way leads past the wall, so the detour leads around the obstacle and
  // as far as the robot gets.
  const std::vector<std::array<double, 2>> obstacle{{1.0, 0.0}};
  std::vector<std::array<double, 2>> points = obstacle;
  for (int i = -30; i <= 30; ++i) {
    points.push_back({3.2, 0.1 * i});
  }
  const auto costmap = obstacle_costmap(points);
  MppiCore controller(Settings{});
  controller.set_route(straight_route(5.0));
  Pose pose;
  double closest = std::numeric_limits<double>::infinity(), widest = 0.0;
  bool led_around = false;
  EXPECT_FALSE(drive(controller, pose, 90.0, costmap, [&](const Pose & at, const VOmega &) {
      closest = std::min(closest, obstacle_distance(points, at));
      widest = std::max(widest, std::abs(at.y));
      if (at.x < 0.3) {
        // The way around the obstacle ends in front of the wall.
        const auto & detour = controller.detour();
        led_around = led_around || (!detour.empty() && detour.back().x > 1.5 &&
        detour.back().x < 3.2 - lethal_distance);
      }
    }));
  EXPECT_TRUE(led_around);
  EXPECT_GT(closest, lethal_distance);
  EXPECT_GT(widest, lethal_distance + graded_distance - 0.03);
  // The robot stands in front of the wall, back on the route.
  EXPECT_GT(pose.x, 2.3);
  EXPECT_LT(pose.x, 3.2 - lethal_distance - 0.22);
  EXPECT_LT(std::abs(pose.y), 0.05);
  EXPECT_FALSE(controller.solve(pose, {}, costmap));
}

TEST(UnicycleMppi, FollowsADetourAlongAnObstacleLongerThanTheLatticeOfItsSearch)
{
  // A fence beside the route, close enough to put cost on it, over 12 m. The search for the
  // way along it starts once and goes on, across the ends of the lattices it is laid on.
  const double fence = 0.40, begin = 1.0, end = 13.0;
  const auto fence_distance = [&](const Pose & pose) {
      double closest = std::numeric_limits<double>::infinity();
      for (const double along : {-0.01, 0.22}) {
        const double x = pose.x + along * std::cos(pose.yaw);
        const double y = pose.y + along * std::sin(pose.yaw);
        closest = std::min(closest, std::hypot(x - std::clamp(x, begin, end), y - fence));
      }
      return closest;
    };
  const Costmap costmap = [&](const Pose & pose) {
      const double distance = fence_distance(pose);
      MapCost cost;
      if (distance <= lethal_distance) {
        cost.collision = std::numeric_limits<double>::infinity();
      } else if (distance < lethal_distance + graded_distance) {
        cost.collision = 0.98 * (1.0 - (distance - lethal_distance) / graded_distance);
      }
      return cost;
    };
  MppiCore controller(Settings{});
  const auto route = straight_route(15.0);
  controller.set_route(route);
  Pose pose;
  double closest = std::numeric_limits<double>::infinity();
  double leftmost = -closest, rightmost = closest;
  int stops = 0, lost = 0;
  bool moving = false;
  EXPECT_TRUE(drive(controller, pose, 150.0, costmap, [&](const Pose & at, const VOmega & command) {
      closest = std::min(closest, fence_distance(at));
      stops += moving && command.v == 0.0;
      moving = command.v > 0.0;
      if (at.x > 2.0 && at.x < 12.0) {
        lost += controller.detour().empty();
        leftmost = std::max(leftmost, at.y);
        rightmost = std::min(rightmost, at.y);
      }
    }));
  EXPECT_EQ(lost, 0);
  EXPECT_EQ(stops, 0);
  // The robot keeps outside the cost of the fence, and no farther from the route than that.
  EXPECT_GT(closest, lethal_distance + graded_distance - 0.03);
  EXPECT_LT(leftmost, fence - lethal_distance - graded_distance + 0.03);
  EXPECT_GT(rightmost, fence - lethal_distance - graded_distance - 0.08);
  EXPECT_LT(distance(pose, route.back()), 0.11);
  EXPECT_TRUE(controller.detour().empty());
}

TEST(UnicycleMppi, StopsInFrontOfABlockedRouteAndFollowsItAsRecordedWithoutDetours)
{
  // A wall across the route, wider than the largest detour.
  std::vector<std::array<double, 2>> wall;
  for (int i = -60; i <= 60; ++i) {
    wall.push_back({2.5, 0.05 * i});
  }
  const auto blocked = obstacle_costmap(wall);
  Settings settings;
  MppiCore controller(settings);
  controller.set_route(straight_route(5.0));
  Pose pose;
  double closest = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(drive(controller, pose, 60.0, blocked, [&](const Pose & at, const VOmega &) {
      closest = std::min(closest, obstacle_distance(wall, at));
    }));
  EXPECT_GT(closest, lethal_distance);
  EXPECT_GT(pose.x, 1.5);
  EXPECT_LT(std::abs(pose.y), 0.05);
  EXPECT_FALSE(controller.solve(pose, {}, blocked));

  // With detours switched off an obstacle on the route stops the robot as well.
  settings.detour_range = 0.0;
  MppiCore direct(settings);
  direct.set_route(straight_route(5.0));
  const auto post = obstacle_costmap({{2.0, 0.0}});
  pose = {};
  EXPECT_FALSE(drive(direct, pose, 60.0, post, [&](const Pose &, const VOmega &) {
      EXPECT_TRUE(direct.detour().empty());
    }));
  EXPECT_LT(pose.x, 2.0);
  EXPECT_LT(std::abs(pose.y), 0.2);
}

TEST(UnicycleMppi, DrivesAwayFromAnObstacleWithinTheMarginBehindIt)
{
  // Somebody stands right behind the robot when the route starts.
  const std::vector<std::array<double, 2>> operator_legs{{-0.30, 0.06}, {-0.33, -0.10}};
  const auto costmap = margin_costmap(operator_legs);
  Settings settings;
  MppiCore controller(settings);
  const auto route = straight_route(3.0);
  controller.set_route(route);
  Pose pose;
  ASSERT_GT(costmap(pose).margin, 0.0);
  const double start = obstacle_distance(operator_legs, pose);
  ASSERT_LT(start, contact_distance + margin_width);
  double closest = start, widest = 0.0;
  bool within = true;
  int left_after = 0, steps = 0;
  EXPECT_TRUE(drive(controller, pose, 60.0, costmap, [&](const Pose & at, const VOmega & command) {
      closest = std::min(closest, obstacle_distance(operator_legs, at));
      widest = std::max(widest, route_error(route, at));
      // The robot drives forward from the first command on and does not turn back.
      EXPECT_GE(command.v, 0.0);
      ++steps;
      if (within && !(costmap(at).margin > 0.0)) {
        within = false;
        left_after = steps;
      }
      // Once it has left the margin it stays out of it.
      EXPECT_TRUE(within || !(costmap(at).margin > 0.0));
    }));
  EXPECT_GT(closest, start - 1e-9);
  EXPECT_FALSE(within);
  EXPECT_LT(left_after * control_interval, 3.0);
  EXPECT_LT(widest, 0.05);
  EXPECT_NEAR(pose.x, 3.0, settings.xy_goal_tolerance);

  // A costmap that does not tell its margin from the cells of the obstacle gives no way out.
  MppiCore stuck(settings);
  stuck.set_route(route);
  const auto plain = obstacle_costmap({{-0.26, 0.03}});
  ASSERT_FALSE(std::isfinite(plain({}).collision));
  EXPECT_FALSE(stuck.solve({}, {}, plain));
}

TEST(UnicycleMppi, StandsWhileEveryWayLeadsDeeperIntoAMarginAndDrivesOnWhenItIsFree)
{
  // Somebody stands in front of the robot, within its margin, between two posts beside its
  // front. The robot cannot back away, and a turn in place would swing its front onto a post.
  const std::vector<std::array<double, 2>> enclosed{{0.47, 0.03}, {0.30, 0.25}, {0.30, -0.25}};
  const auto costmap = margin_costmap(enclosed);
  Settings settings;
  MppiCore controller(settings);
  controller.set_route(straight_route(3.0));
  Pose pose;
  ASSERT_GT(costmap(pose).margin, 0.0);
  for (int cycle = 0; cycle < 40; ++cycle) {
    EXPECT_FALSE(controller.solve(pose, {}, costmap));
  }
  // The next solve after they have left drives on. Nothing waits or has to be reset.
  const auto free = margin_costmap({});
  const auto result = controller.solve(pose, {}, free);
  ASSERT_TRUE(result);
  EXPECT_GT(result->command.v, 0.0);
  EXPECT_TRUE(drive(controller, pose, 60.0, free, [](const Pose &, const VOmega &) {}));
}

TEST(UnicycleMppi, TurnsAwayFromAnObstacleInFrontOfItAndGoesAroundIt)
{
  // Somebody stands in front of the robot, within its margin. Every way ahead leads closer,
  // and the robot cannot back away. It turns in place, which takes its front away from them,
  // leaves the margin sideways and passes around them.
  const std::vector<std::array<double, 2>> bystander{{0.47, 0.03}};
  const auto costmap = margin_costmap(bystander);
  MppiCore controller(Settings{});
  const auto route = straight_route(3.0);
  controller.set_route(route);
  Pose pose;
  ASSERT_GT(costmap(pose).margin, 0.0);
  const double start = obstacle_distance(bystander, pose);
  const auto first = controller.solve(pose, {}, costmap);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->command.v, 0.0);
  EXPECT_NE(first->command.omega, 0.0);
  // The way is searched from within the margin, and leaves the route sideways.
  const auto way = controller.detour();
  ASSERT_GT(way.size(), 3u);
  EXPECT_EQ(way[1].x, way[0].x);
  EXPECT_EQ(way[2].x, way[0].x);
  double closest = start, widest = 0.0;
  int turns = 0, direction = 0, reversals = 0;
  EXPECT_TRUE(drive(controller, pose, 60.0, costmap, [&](const Pose & at, const VOmega & command) {
      closest = std::min(closest, obstacle_distance(bystander, at));
      widest = std::max(widest, std::abs(at.y));
      EXPECT_GE(command.v, 0.0);
      if (command.v == 0.0 && command.omega != 0.0) {
        ++turns;
        const int now = command.omega > 0.0 ? 1 : -1;
        reversals += direction != 0 && now != direction;
        direction = now;
      }
      // It is never on a cell of the obstacle.
      const auto here = costmap(at);
      EXPECT_TRUE(std::isfinite(here.collision) || here.margin > 0.0);
    }));
  EXPECT_GT(turns, 5);
  // It turns away from the route once and back to it once.
  EXPECT_LE(reversals, 1);
  EXPECT_GT(closest, start - 0.015);
  EXPECT_GT(widest, 0.3);
  EXPECT_LT(distance(pose, route.back()), 0.11);
  EXPECT_TRUE(controller.detour().empty());
}

TEST(UnicycleMppi, ComesNoCloserToAnObstacleWhoseMarginItStandsIn)
{
  struct Run
  {
    bool reached{};
    Pose pose;
    double deepened{};  // Most that the robot lay deeper in the margin than it had been.
    double approached{};  // Most that the body came closer to the obstacle than at the start.
    double side{};  // Largest distance from the route, to the left positive.
  };
  const auto run = [](const std::array<double, 2> & post) {
      const std::vector<std::array<double, 2>> points{post};
      const auto costmap = margin_costmap(points);
      MppiCore controller(Settings{});
      controller.set_route(straight_route(3.0));
      Run run;
      double least = costmap(run.pose).margin;
      EXPECT_GT(least, 0.2);
      const double start = obstacle_distance(points, run.pose);
      VOmega command;
      for (double time = 0.0; time < 40.0 && !run.reached; time += control_interval) {
        // The robot moves where it may and stands where it may not. Either way the next
        // solve starts from where it is.
        const auto result = controller.solve(run.pose, command, costmap);
        run.reached = result && result->goal_reached;
        command = result ? result->command : VOmega{};
        run.pose = advance(run.pose, command, control_interval);
        const auto here = costmap(run.pose);
        // It is never on a cell of the obstacle.
        EXPECT_TRUE(std::isfinite(here.collision) || here.margin > 0.0);
        run.deepened = std::max(run.deepened, here.margin - least);
        if (here.margin > 0.0) {
          least = std::min(least, here.margin);
        }
        run.approached = std::max(run.approached, start - obstacle_distance(points, run.pose));
        if (std::abs(run.pose.y) > std::abs(run.side)) {
          run.side = run.pose.y;
        }
      }
      return run;
    };

  // An obstacle ahead on the left, within the margin of the front of the robot. Straight
  // ahead the robot would pass it closer than it is now. It gives way to the right instead,
  // passes and returns to the route.
  ASSERT_LT(
    obstacle_distance({{0.36, 0.25}}, {0.14, 0.0, 0.0}),
    obstacle_distance({{0.36, 0.25}}, {}) - 0.02);
  const auto passed = run({0.36, 0.25});
  EXPECT_TRUE(passed.reached);
  EXPECT_LT(passed.side, -0.15);
  EXPECT_LT(passed.deepened, 0.15);
  EXPECT_LT(passed.approached, 0.015);

  // Further in front of the robot, it gives way as far as that takes it no closer.
  const auto blocked = run({0.40, 0.22});
  EXPECT_LT(blocked.side, 0.01);
  EXPECT_LT(blocked.deepened, 0.15);
  EXPECT_LT(blocked.approached, 0.015);

  // Straight ahead of it every way ahead leads closer. The robot turns in place away from the
  // obstacle and goes around it on the other side, and comes no closer on that way either.
  const auto ahead = run({0.45, 0.15});
  EXPECT_TRUE(ahead.reached);
  EXPECT_LT(ahead.side, -0.15);
  EXPECT_LT(ahead.deepened, 0.15);
  EXPECT_LT(ahead.approached, 0.015);
}

TEST(UnicycleMppi, TurnsInPlaceOnlyWhileTheBodyKeepsClear)
{
  // The route leaves to the left, so the robot turns in place first.
  std::vector<Pose> route;
  for (int i = 0; i <= 50; ++i) {
    route.push_back({0.0, 0.04 * i, pi / 2.0});
  }
  Settings settings;
  const auto turn = [&](const Costmap & costmap, Pose & pose) {
      MppiCore controller(settings);
      controller.set_route(route);
      VOmega command;
      int turning = 0;
      for (int cycle = 0; cycle < 200; ++cycle) {
        const auto result = controller.solve(pose, command, costmap);
        if (!result) {
          return std::pair{false, turning};
        }
        command = result->command;
        if (command.v > 0.0) {
          return std::pair{true, turning};
        }
        turning += command.omega > 0.0;
        EXPECT_GE(command.omega, 0.0);
        pose = advance(pose, command, control_interval);
      }
      return std::pair{false, turning};
    };

  // Somebody behind the robot, within its margin, does not keep it from turning: the rear of
  // the body stays where it is. Then the robot drives away.
  Pose pose;
  const auto behind = margin_costmap({{-0.25, -0.20}});
  const double depth = behind(pose).margin;
  ASSERT_GT(depth, 0.0);
  auto [drove, turned] = turn(behind, pose);
  EXPECT_TRUE(drove);
  EXPECT_GT(turned, 10);
  EXPECT_GT(pose.yaw, pi / 4.0);
  EXPECT_LT(behind(pose).margin, depth + 0.15);

  // An obstacle that the front of the body would swing into stops the turn before its margin.
  pose = {};
  const std::vector<std::array<double, 2>> post{{0.20, 0.50}};
  const auto beside = margin_costmap(post);
  ASSERT_TRUE(std::isfinite(beside(pose).collision));
  ASSERT_GT(beside({0.0, 0.0, 1.2}).margin, 0.0);
  std::tie(drove, turned) = turn(beside, pose);
  EXPECT_FALSE(drove);
  EXPECT_GT(turned, 3);
  EXPECT_GT(pose.yaw, 0.3);
  EXPECT_LT(pose.yaw, 1.0);
  EXPECT_TRUE(std::isfinite(beside(pose).collision));

  // On a cell of an obstacle the robot does not turn at all.
  pose = {};
  std::tie(drove, turned) = turn(obstacle_costmap({{-0.20, 0.0}}), pose);
  EXPECT_FALSE(drove);
  EXPECT_EQ(turned, 0);
}

TEST(UnicycleMppi, IgnoresACostmapWithoutCostOnTheRoute)
{
  Settings settings;
  settings.random_seed = 3;
  MppiCore plain(settings), mapped(settings);
  const std::vector<Pose> route{{}, {1.0, 0.0, 0.0}, {2.0, 0.6, 0.6}, {3.0, 0.6, 0.0}};
  plain.set_route(route);
  mapped.set_route(route);
  // The obstacle stays outside the reach of its cost from the route.
  const auto costmap = obstacle_costmap({{1.0, -0.8}});
  Pose pose;
  VOmega command;
  for (int step = 0; step < 200; ++step) {
    const auto a = plain.solve(pose, command, {});
    const auto b = mapped.solve(pose, command, costmap);
    ASSERT_TRUE(a && b);
    ASSERT_EQ(a->command.v, b->command.v);
    ASSERT_EQ(a->command.omega, b->command.omega);
    EXPECT_TRUE(mapped.detour().empty());
    command = a->command;
    pose = advance(pose, command, control_interval);
  }
}

TEST(UnicycleMppi, RepeatsTheCommandsForTheSameSeed)
{
  Settings settings;
  settings.random_seed = 7;
  MppiCore first(settings), second(settings);
  settings.random_seed = 8;
  MppiCore other(settings);
  const std::vector<Pose> route{{}, {0.5, 0.0, 0.0}, {1.0, 0.3, 0.6}};
  first.set_route(route);
  second.set_route(route);
  other.set_route(route);
  bool differs = false;
  Pose pose;
  VOmega command;
  for (int step = 0; step < 40; ++step) {
    const auto a = first.solve(pose, command, {});
    const auto b = second.solve(pose, command, {});
    const auto c = other.solve(pose, command, {});
    ASSERT_TRUE(a && b && c);
    EXPECT_EQ(a->command.v, b->command.v);
    EXPECT_EQ(a->command.omega, b->command.omega);
    differs = differs || a->command.omega != c->command.omega;
    command = a->command;
    pose = advance(pose, command, control_interval);
  }
  EXPECT_TRUE(differs);
}

TEST(UnicycleMppi, PlansAsBeforeWithoutAnActuatorResponseOrTiming)
{
  Settings settings;
  settings.random_seed = 5;
  Settings slow = settings;
  slow.actuator_dead_time = 0.1;
  slow.actuator_time_constant = 0.2;
  slow.wheel_accel_limit = 0.1;
  // The first plans from the pose. The second is told the times of a current pose and has no
  // response to replay. The third has a response and is not told the times.
  MppiCore plain(settings), timed(settings), untimed(slow);
  const std::vector<Pose> route{{}, {0.5, 0.0, 0.0}, {1.0, 0.3, 0.6}};
  plain.set_route(route);
  timed.set_route(route);
  untimed.set_route(route);
  Pose pose;
  VOmega command;
  for (int step = 0; step < 40; ++step) {
    const double time = control_interval * step;
    const auto a = plain.solve(pose, command, {});
    const auto b = timed.solve(pose, command, {}, Timing{time, time});
    const auto c = untimed.solve(pose, command, {});
    ASSERT_TRUE(a && b && c);
    EXPECT_EQ(a->command.v, b->command.v);
    EXPECT_EQ(a->command.omega, b->command.omega);
    EXPECT_EQ(a->command.v, c->command.v);
    EXPECT_EQ(a->command.omega, c->command.omega);
    EXPECT_EQ(timed.optimal_trajectory().front().x, pose.x);
    command = a->command;
    timed.command_sent(command, time);
    untimed.command_sent(command, time);
    pose = advance(pose, command, control_interval);
  }
}

TEST(UnicycleMppi, StartsTheRolloutsWhereTheSentCommandsTakeTheRobot)
{
  const std::vector<Pose> route{{}, {3.0, 0.0, 0.0}};
  // Sends one command every control interval from time zero, then solves at the given time with
  // a pose measured 0.1 s earlier at the origin. Returns where the rollouts start.
  const auto predicted_start = [&](
    const Settings & settings, const VOmega & command, int commands, double command_time) {
      MppiCore controller(settings);
      controller.set_route(route);
      for (int i = 0; i < commands; ++i) {
        controller.command_sent(command, control_interval * i);
      }
      EXPECT_TRUE(controller.solve({}, command, {}, Timing{command_time - 0.1, command_time}));
      const auto & predicted = controller.optimal_trajectory();
      EXPECT_FALSE(predicted.empty());
      return predicted.empty() ? Pose{} : predicted.front();
    };

  // A dead time of 0.2 s: the command of the solve acts 0.3 s after the pose was measured, and
  // the robot follows the arc of the commands sent before for that time.
  Settings delayed;
  delayed.actuator_dead_time = 0.2;
  const VOmega turning{0.15, 0.3};
  const double angle = turning.omega * 0.3, radius = turning.v / turning.omega;
  auto start = predicted_start(delayed, turning, 21, 1.05);
  EXPECT_NEAR(start.x, radius * std::sin(angle), 1e-5);
  EXPECT_NEAR(start.y, radius * (1.0 - std::cos(angle)), 1e-5);
  EXPECT_NEAR(start.yaw, angle, 1e-9);

  // Wheels that have settled on the command follow the same arc.
  Settings slow = delayed;
  slow.actuator_time_constant = 0.15;
  slow.wheel_accel_limit = 0.264;
  start = predicted_start(slow, turning, 121, 6.05);
  EXPECT_NEAR(start.x, radius * std::sin(angle), 1e-5);
  EXPECT_NEAR(start.y, radius * (1.0 - std::cos(angle)), 1e-5);
  EXPECT_NEAR(start.yaw, angle, 1e-9);

  // From rest the first command reaches the wheels at 0.2 s. With an acceleration limit of
  // 0.1 m/s^2 the speed is 0.1 (t - 0.2) between the pose at 0.95 s and the start at 1.25 s.
  const VOmega straight{0.2, 0.0};
  Settings ramping = delayed;
  ramping.wheel_accel_limit = 0.1;
  start = predicted_start(ramping, straight, 21, 1.05);
  EXPECT_NEAR(start.x, 0.05 * (1.05 * 1.05 - 0.75 * 0.75), 1e-9);
  EXPECT_NEAR(start.y, 0.0, 1e-12);

  // A wheel slows down within its own limit. The wheels run at `before` until commands of
  // `after` start at 5 s and reach them at 5.2 s.
  Settings braking = ramping;
  braking.wheel_decel_limit = 0.3;
  const auto start_after_change = [&](double before, double after, double command_time) {
      MppiCore controller(braking);
      controller.set_route(route);
      for (int i = 0; i < 100; ++i) {
        controller.command_sent({before, 0.0}, control_interval * i);
      }
      for (int i = 100; control_interval * i < command_time; ++i) {
        controller.command_sent({after, 0.0}, control_interval * i);
      }
      const Timing timing{command_time - 0.1, command_time};
      EXPECT_TRUE(controller.solve({}, {before, 0.0}, {}, timing));
      const auto & predicted = controller.optimal_trajectory();
      EXPECT_FALSE(predicted.empty());
      return predicted.empty() ? Pose{} : predicted.front();
    };
  // From 0.2 to 0.1 m/s the speed is 0.2 - 0.3 (t - 5.2). The pose is from 5.15 s and the
  // rollouts start at 5.45 s. Speeding up still takes the limit of 0.1 m/s^2.
  start = start_after_change(0.2, 0.1, 5.25);
  EXPECT_NEAR(start.x, 0.2 * 0.05 + 0.2 * 0.25 - 0.5 * 0.3 * 0.25 * 0.25, 1e-9);
  start = predicted_start(braking, straight, 21, 1.05);
  EXPECT_NEAR(start.x, 0.05 * (1.05 * 1.05 - 0.75 * 0.75), 1e-9);
  // A wheel that reverses slows down to rest at 0.3 m/s^2, which it reaches a third of a
  // second after 5.2 s, and speeds up backward at 0.1 m/s^2 from there.
  start = start_after_change(0.1, -0.1, 6.05);
  const double from = 5.95 - (5.2 + 0.1 / 0.3), to = from + 0.3;
  EXPECT_NEAR(start.x, -0.05 * (to * to - from * from), 1e-9);

  // With a time constant of 0.15 s the speed is 0.2 (1 - exp(-(t - 0.2) / 0.15)) instead,
  // here between the pose at 0.75 s and the start at 1.05 s.
  Settings lagging = delayed;
  lagging.actuator_time_constant = 0.15;
  start = predicted_start(lagging, straight, 17, 0.85);
  EXPECT_NEAR(
    start.x, 0.2 * (0.3 - 0.15 * (std::exp(-0.55 / 0.15) - std::exp(-0.85 / 0.15))), 1e-9);

  // The chassis stops when its commands end, so a later pose is where the robot stays.
  start = predicted_start(delayed, turning, 21, 2.05);
  EXPECT_EQ(start.x, 0.0);
  EXPECT_EQ(start.y, 0.0);
  EXPECT_EQ(start.yaw, 0.0);
}

TEST(UnicycleMppi, KeepsTheSentCommandsAcrossManeuversAndRoutes)
{
  Settings settings;
  settings.actuator_dead_time = 0.2;
  MppiCore controller(settings);
  const std::vector<Pose> route{{}, {3.0, 0.0, 0.0}};
  controller.set_route(route);
  const VOmega cruising{0.15, 0.0};
  for (int i = 0; i <= 20; ++i) {
    controller.command_sent(cruising, control_interval * i);
  }

  // A heading far off the route makes the controller brake, which clears its plan.
  const auto braking = controller.solve({0.0, 0.0, 1.5}, cruising, {}, Timing{1.0, 1.05});
  ASSERT_TRUE(braking);
  EXPECT_EQ(braking->command.v, 0.0);
  EXPECT_EQ(braking->command.omega, 0.0);
  EXPECT_TRUE(controller.optimal_trajectory().empty());
  controller.set_route(route);

  // The wheels still run on the commands sent before: 0.25 s at 0.15 m/s from the pose.
  ASSERT_TRUE(controller.solve({}, {}, {}, Timing{1.0, 1.05}));
  ASSERT_FALSE(controller.optimal_trajectory().empty());
  EXPECT_NEAR(controller.optimal_trajectory().front().x, 0.15 * 0.25, 1e-9);
}

// The settings of the Misachiya robot: its speeds, the start speed of its ESCs and the limit
// within which its wheels speed up and slow down.
Settings misachiya_settings()
{
  Settings settings;
  settings.wheel_speed_limit = 0.45;
  settings.max_linear_speed = 0.45;
  settings.max_angular_speed = 1.33;
  settings.reference_speed = 0.30;
  settings.velocity_weight = 30.0;
  settings.wheel_speed_floor = 0.0754;
  settings.wheel_accel_limit = 0.264;
  settings.wheel_decel_limit = 0.264;
  return settings;
}

struct Passage
{
  bool reached{};
  int turning{};  // Solves that commanded a turn in place.
  int reversals{};  // Times a turn in place followed one in the other direction.
  int blocked{};  // Solves without a trajectory.
  // Distance to the obstacle where the robot stopped within its margin, and the closest
  // that it came to the obstacle after that.
  double rest{std::numeric_limits<double>::infinity()};
  double closest_after{std::numeric_limits<double>::infinity()};
  double widest{};
};

// Follows a route on the slow drive with poses of the given age. The costmap may depend on
// the time and on where the robot is.
template<typename Map>
Passage pass_on_slow_drive(
  const std::vector<Pose> & route, double latency, double seconds,
  const std::vector<std::array<double, 2>> & obstacle, Map && costmap_at)
{
  MppiCore controller(misachiya_settings());
  controller.set_route(route);
  SlowDrive drive({}, 0.5, 0.5);
  drive.latency = latency;
  Passage passage;
  int direction = 0;
  for (double time = 0.0; time < seconds && !passage.reached; time += control_interval) {
    const Costmap costmap = costmap_at(drive);
    const auto observed = drive.observed();
    const double command_time = drive.time + SlowDrive::compute;
    const auto result = controller.solve(
      observed.pose, observed.velocity, costmap, Timing{observed.time, command_time});
    passage.reached = result && result->goal_reached;
    passage.blocked += !result;
    const VOmega command = result ? result->command : VOmega{};
    if (command.v == 0.0 && command.omega != 0.0) {
      ++passage.turning;
      const int now = command.omega > 0.0 ? 1 : -1;
      passage.reversals += direction != 0 && now != direction;
      direction = now;
    }
    controller.command_sent(command, command_time);
    drive.send(command, command_time);
    for (int i = 0; i < 50; ++i) {
      drive.step(0.001);
      passage.widest = std::max(passage.widest, std::abs(drive.pose.y));
      if (obstacle.empty()) {
        continue;
      }
      // The robot has stopped when it drives slower than the speed its turn in place waits
      // for.
      const double away = obstacle_distance(obstacle, drive.pose);
      if (!std::isfinite(passage.rest) && costmap && costmap(drive.pose).margin > 0.0 &&
        std::abs(drive.velocity().v) < 0.03)
      {
        passage.rest = away;
      }
      if (std::isfinite(passage.rest)) {
        passage.closest_after = std::min(passage.closest_after, away);
      }
    }
  }
  return passage;
}

TEST(UnicycleMppi, TurnsInPlaceWithoutPassingItsTargetOnADriveWithOldPoses)
{
  // The route turns back sharply, so the robot turns in place there by more than half a turn
  // less a little. Its wheels slow down within their limit, and its poses are 0.2 to 0.3 s
  // old, as they are on the robot. A turn at the full rate up to its target passes the target
  // by so much that the robot has to turn back, and then passes it again.
  std::vector<Pose> route;
  for (int i = 0; i <= 50; ++i) {
    route.push_back({0.04 * i, 0.0, 0.0});
  }
  for (int i = 1; i <= 50; ++i) {
    route.push_back({2.0 + 0.04 * i * std::cos(0.9 * pi), 0.04 * i * std::sin(0.9 * pi), 0.9 * pi});
  }
  for (const double latency : {0.05, 0.20}) {
    SCOPED_TRACE(latency);
    const auto passage = pass_on_slow_drive(
      route, latency, 60.0, {}, [](const SlowDrive &) {return Costmap{};});
    EXPECT_TRUE(passage.reached);
    EXPECT_GT(passage.turning, 20);
    EXPECT_EQ(passage.reversals, 0);
    EXPECT_EQ(passage.blocked, 0);
  }
}

TEST(UnicycleMppi, LeavesTheMarginOfAnObstacleThatComesUpRightInFrontOfIt)
{
  // The robot drives at 0.3 m/s when an obstacle on the route is first seen 0.7 m ahead, and
  // the costmap holds it 0.3 s later. The robot cannot stop in front of the margin and comes
  // to rest within it. From there it turns in place, leaves the margin sideways, and passes.
  const std::vector<std::array<double, 2>> obstacle{{2.0, 0.0}};
  const auto seen = clearance_costmap(obstacle);
  const auto unseen = clearance_costmap({});
  for (const double latency : {0.05, 0.20}) {
    SCOPED_TRACE(latency);
    double appeared = std::numeric_limits<double>::infinity();
    const auto passage = pass_on_slow_drive(
      straight_route(6.0), latency, 90.0, obstacle, [&](const SlowDrive & drive) {
        if (!std::isfinite(appeared) && drive.pose.x >= 2.0 - 0.7) {
          appeared = drive.time;
        }
        return drive.time >= appeared + 0.3 ? seen : unseen;
      });
    EXPECT_TRUE(passage.reached);
    // It came to rest within the margin, and no closer to the obstacle after that than the
    // margin allows a robot that stands in it.
    ASSERT_TRUE(std::isfinite(passage.rest));
    EXPECT_LT(passage.rest, 0.32);
    EXPECT_GT(passage.closest_after, passage.rest - 0.02);
    EXPECT_GT(passage.widest, 0.4);
    // It turns away from the route and back to it, and does not swing to and fro.
    EXPECT_LE(passage.reversals, 2);
    EXPECT_LT(passage.blocked, 20);
  }
}

TEST(UnicycleMppi, StopsWeavingOnASlowDriveWithItsResponse)
{
  Settings modelled;
  modelled.actuator_dead_time = SlowDrive::transport;
  modelled.actuator_time_constant = SlowDrive::lag;
  modelled.wheel_accel_limit = SlowDrive::host_accel;
  for (const std::uint32_t seed : {0u, 1u, 2u}) {
    Settings plain;
    plain.random_seed = modelled.random_seed = seed;
    // Planning as if the wheels followed a command at once swings the heading back and forth.
    const auto weaving = follow_straight_route(plain, SlowDrive::host_accel, false);
    ASSERT_TRUE(weaving.completed);
    EXPECT_GT(weaving.heading_rms, 0.08);
    EXPECT_GT(weaving.yaw_rate_rms, 0.20);

    const auto steady = follow_straight_route(modelled, SlowDrive::host_accel, true);
    ASSERT_TRUE(steady.completed);
    EXPECT_LT(steady.heading_rms, 0.04);
    EXPECT_LT(steady.yaw_rate_rms, 0.10);
    EXPECT_LT(3.0 * steady.heading_rms, weaving.heading_rms);
    EXPECT_EQ(steady.stops, 0);
    // The commands do not run ahead of what the wheels deliver.
    EXPECT_LT(steady.command_lead, 0.25);
  }

  // A response that is 30 % off in every part still steadies the heading.
  for (const double scale : {0.7, 1.3}) {
    Settings mismatched = modelled;
    mismatched.random_seed = 0;
    mismatched.actuator_dead_time *= scale;
    mismatched.actuator_time_constant *= scale;
    mismatched.wheel_accel_limit *= scale;
    const auto steady = follow_straight_route(mismatched, SlowDrive::host_accel, true);
    ASSERT_TRUE(steady.completed);
    EXPECT_LT(steady.heading_rms, 0.04);
    EXPECT_LT(steady.yaw_rate_rms, 0.10);
    EXPECT_EQ(steady.stops, 0);
  }
}

TEST(UnicycleMppi, FollowsAnEscWithATighterAccelerationLimit)
{
  const double esc_accel = 0.094;  // 10 RPM/s
  Settings plain;
  // Without the response the heading swings past 45 degrees and the robot stops to turn back.
  const auto weaving = follow_straight_route(plain, esc_accel, false);
  ASSERT_TRUE(weaving.completed);
  EXPECT_GT(weaving.heading_rms, 0.25);
  EXPECT_GT(weaving.stops, 0);

  Settings modelled;
  modelled.actuator_dead_time = SlowDrive::transport;
  modelled.actuator_time_constant = SlowDrive::lag;
  modelled.wheel_accel_limit = esc_accel;
  const auto steady = follow_straight_route(modelled, esc_accel, true);
  ASSERT_TRUE(steady.completed);
  EXPECT_LT(steady.heading_rms, 0.04);
  EXPECT_LT(steady.yaw_rate_rms, 0.10);
  EXPECT_EQ(steady.stops, 0);

  // A limit taken from the host, almost three times too high, still removes most of the swing.
  modelled.wheel_accel_limit = SlowDrive::host_accel;
  const auto optimistic = follow_straight_route(modelled, esc_accel, true);
  ASSERT_TRUE(optimistic.completed);
  EXPECT_LT(3.0 * optimistic.heading_rms, weaving.heading_rms);
  EXPECT_EQ(optimistic.stops, 0);
}

TEST(UnicycleMppi, FollowsAnEscThatLimitsOnlyTheAcceleration)
{
  // The ESCs of the robot speed a wheel up at 10 RPM/s and let it slow down as fast as the
  // host asks, which is 28 RPM/s.
  const double esc_accel = 0.094, esc_decel = 10.0;
  Settings plain;
  const auto weaving = follow_straight_route(plain, esc_accel, false, esc_decel);
  ASSERT_TRUE(weaving.completed);
  EXPECT_GT(weaving.heading_rms, 0.08);

  Settings modelled;
  modelled.actuator_dead_time = SlowDrive::transport;
  modelled.actuator_time_constant = SlowDrive::lag;
  modelled.wheel_accel_limit = esc_accel;
  modelled.wheel_decel_limit = SlowDrive::host_accel;
  const auto steady = follow_straight_route(modelled, esc_accel, true, esc_decel);
  ASSERT_TRUE(steady.completed);
  EXPECT_LT(steady.heading_rms, 0.04);
  EXPECT_LT(steady.yaw_rate_rms, 0.10);
  EXPECT_LT(3.0 * steady.heading_rms, weaving.heading_rms);
  EXPECT_EQ(steady.stops, 0);
}
}  // namespace
}  // namespace mppi_unicycle
