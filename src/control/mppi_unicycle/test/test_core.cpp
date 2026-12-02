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
      if (observation.time + pose_latency <= time + 1e-9) {
        latest = observation;
      }
    }
    return latest;
  }

  double esc_accel, esc_decel;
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

// A drive like the Misachiya chassis with its sensorless ESCs, as its turns in place show it
// (docs/drive-identification.md of misachiya_ws, 2026-12-02). A wheel at rest that is asked to
// turn starts on the schedule of its ESC: it stands for 0.10 s and is at the start speed 0.45 s
// after the request. The chassis holds it there until `hold` after the request, whatever the
// command asks for, and then moves the wheel targets toward the command by one ratio within
// its acceleration limit. A wheel that is to stop or to reverse slows down to the start speed
// and is handed to the ESC, which stops it within 0.12 s after 0.03 s. A wheel starts again
// 0.10 s later. The robot turns on a track that is wider than the configured one. Localization
// delivers poses at 10 Hz, 0.13 s after it measured them.
struct SensorlessDrive
{
  static constexpr double floor = 0.0754;  // m/s, the start speed of a wheel
  static constexpr double host_accel = 0.264;
  static constexpr double half_track = 0.14;  // The chassis turns commands into wheel speeds.
  static constexpr double transport = 0.01;
  static constexpr double compute = 0.003;
  static constexpr double command_timeout = 0.30;
  static constexpr double start_dead = 0.10;
  static constexpr double start_ramp = 0.35;
  static constexpr double idle = 0.10;
  static constexpr double pose_period = 0.10;

  enum class Phase {rest, starting, running, braking};

  struct Wheel
  {
    Phase phase{Phase::rest};
    double since{};
    double target{};
    double speed{};
    double brake_from{};
  };

  struct Observation
  {
    double time;
    Pose pose;
  };

  explicit SensorlessDrive(const Pose & start)
  : pose(start), observations{{0.0, start}}, delivered{0.0, start}
  {
  }

  void send(const VOmega & command, double at)
  {
    sent.push_back({at, command});
  }

  std::array<double, 2> targets() const
  {
    return {wheels[0].target, wheels[1].target};
  }

  bool held() const
  {
    return wheels[0].phase == Phase::starting || wheels[1].phase == Phase::starting;
  }

  double yaw_rate() const
  {
    return (wheels[1].speed - wheels[0].speed) / turn_track;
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
    const std::array<double, 2> wanted{
      command.v - half_track * command.omega, command.v + half_track * command.omega};
    for (std::size_t i = 0; i < wheels.size(); ++i) {
      auto & wheel = wheels[i];
      if (wheel.phase == Phase::braking && time - wheel.since >= stop_dead + brake + idle) {
        wheel.phase = Phase::rest;
      }
      if (wheel.phase == Phase::rest && wanted[i] != 0.0) {
        wheel = {Phase::starting, time, std::copysign(floor, wanted[i]), 0.0, 0.0};
        ++starts;
      }
      if (wheel.phase == Phase::starting && wanted[i] * wheel.target <= 0.0) {
        wheel = {Phase::braking, time, 0.0, wheel.speed, wheel.speed};
      }
      if (wheel.phase == Phase::starting && time - wheel.since >= hold) {
        wheel.phase = Phase::running;
      }
    }
    // Running wheels follow the command by one ratio. One that is to stop or to reverse slows
    // down, and a wheel that starts keeps the other one from speeding up.
    double slew = 1.0;
    std::array<double, 2> goal{};
    for (std::size_t i = 0; i < wheels.size(); ++i) {
      const auto & wheel = wheels[i];
      if (wheel.phase != Phase::running) {
        continue;
      }
      goal[i] = wanted[i] * wheel.target <= 0.0 ? 0.0 : wanted[i];
      if (held()) {
        goal[i] = std::copysign(
          std::min(std::abs(goal[i]), std::max(floor, std::abs(wheel.target))), goal[i]);
      }
      slew = std::max(slew, std::abs(goal[i] - wheel.target) / (host_accel * dt));
    }
    for (std::size_t i = 0; i < wheels.size(); ++i) {
      auto & wheel = wheels[i];
      if (wheel.phase == Phase::running) {
        wheel.target += (goal[i] - wheel.target) / slew;
        wheel.speed = wheel.target;
        if (goal[i] == 0.0 && std::abs(wheel.target) < floor) {
          wheel = {Phase::braking, time, 0.0, wheel.speed, wheel.speed};
        }
      } else if (wheel.phase == Phase::starting) {
        wheel.speed = wheel.target *
          std::clamp((time - wheel.since - start_dead) / start_ramp, 0.0, 1.0);
      } else if (wheel.phase == Phase::braking) {
        wheel.speed = wheel.brake_from *
          (1.0 - std::clamp((time - wheel.since - stop_dead) / brake, 0.0, 1.0));
      } else {
        wheel.speed = 0.0;
      }
    }
    const double forward = 0.5 * (wheels[0].speed + wheels[1].speed);
    const double turn = yaw_rate();
    const double heading = pose.yaw + 0.5 * dt * turn;
    turned += std::abs(turn) * dt;
    pose = {pose.x + dt * forward * std::cos(heading), pose.y + dt * forward * std::sin(heading),
      wrap(pose.yaw + dt * turn)};
    time += dt;
    if (time + 1e-9 >= observations.back().time + pose_period) {
      observations.push_back({time, pose});
    }
    // The velocity is what the controller node makes of the poses that have arrived.
    while (!observations.empty() && observations.front().time + pose_latency <= time + 1e-9) {
      const auto arrived = observations.front();
      observations.pop_front();
      const double span = arrived.time - delivered.time;
      if (span > 0.0) {
        const double change = wrap(arrived.pose.yaw - delivered.pose.yaw);
        const double along = delivered.pose.yaw + 0.5 * change;
        const VOmega instant{
          ((arrived.pose.x - delivered.pose.x) * std::cos(along) +
          (arrived.pose.y - delivered.pose.y) * std::sin(along)) / span, change / span};
        const double weight = span / (0.12 + span);
        velocity = {velocity.v + weight * (instant.v - velocity.v),
          velocity.omega + weight * (instant.omega - velocity.omega)};
      }
      delivered = arrived;
    }
  }

  double hold{0.85};  // s from the request until a starting wheel may leave the start speed
  double turn_track{0.287};  // m on which the wheel speeds turn the robot
  double stop_dead{0.03};  // s for which an ESC keeps a wheel at its speed before it stops it
  double brake{0.12};  // s that an ESC takes to stop a wheel from its start speed
  double pose_latency{0.13};  // s from a pose to its delivery
  double time{};
  Pose pose;
  double turned{};  // rad the robot has turned, to either side
  int starts{};  // Starts of a wheel so far.
  std::array<Wheel, 2> wheels{};
  std::deque<std::pair<double, VOmega>> sent;
  std::deque<Observation> observations;
  Observation delivered;  // The newest pose that localization has delivered.
  VOmega velocity;
};

// The values that identify_drive_response gave for the turns in place of 2026-12-02.
Settings identified_turns()
{
  Settings settings;
  settings.wheel_speed_limit = 0.2827;
  settings.wheel_accel_limit = settings.wheel_decel_limit = 0.264;
  settings.turn_track_width = 0.287;
  settings.turn_start_delay = 0.25;
  settings.turn_stop_delay = 0.022;
  settings.turn_stop_angle = 0.025;
  return settings;
}

struct TurnRun
{
  bool drove{};  // The controller went on to drive, or reached the goal.
  double turn_seconds{};  // Time until then.
  // Heading of the robot once its last turn has run out: 0.3 s after the controller went on to
  // drive, before the wheels have started forward, or at the goal.
  double heading{};
  double turned{};  // rad the robot turned in all.
  int turns{};  // Turns in place that were commanded.
  int reversals{};  // Turns that followed one to the other side.
  double fastest{};  // Largest yaw rate of the robot.
  double offset{};  // Largest distance from the route once the robot drives.
  double seconds{};  // Time until the robot is a metre along the route or at the goal.
  bool reached{};
};

// Lets the controller turn the drive in place and drive on along the route, or to the goal yaw.
// With `report` the controller is told the wheel targets of the chassis, as the node does.
// `late` gives the start of a wheel, counted from one, that the chassis holds for longer.
TurnRun turn_on_sensorless_drive(
  const Settings & settings, const std::vector<Pose> & route, SensorlessDrive drive, bool report,
  const Costmap & costmap = {})
{
  MppiCore controller(settings);
  controller.set_route(route);
  const Pose start = drive.pose;
  TurnRun run;
  double side = 0.0;
  bool turning = false;
  bool driving = false;
  for (int tick = 0; tick < 600; ++tick) {
    const double command_time = drive.time + SensorlessDrive::compute;
    const auto result = controller.solve(
      drive.delivered.pose, drive.velocity, costmap, Timing{drive.delivered.time, command_time});
    VOmega command;
    if (result) {
      command = result->command;
      if (result->goal_reached && std::abs(drive.velocity.v) < 0.04 &&
        std::abs(drive.velocity.omega) < 0.15)
      {
        run.reached = true;
      }
    }
    controller.command_sent(command, command_time);
    drive.send(command, command_time);
    if (command.v == 0.0 && command.omega != 0.0) {
      if (!turning) {
        ++run.turns;
        run.reversals += side * command.omega < 0.0;
        side = command.omega;
      }
      turning = true;
    } else {
      turning = false;
    }
    if (!driving && (command.v > 0.0 || run.reached)) {
      driving = true;
      run.drove = true;
      run.turn_seconds = drive.time;
    }
    for (int i = 0; i < 50; ++i) {
      drive.step(0.001);
      if (report && i % 20 == 19) {
        controller.wheels_reported(drive.targets(), drive.held(), drive.time);
      }
      run.fastest = std::max(run.fastest, std::abs(drive.yaw_rate()));
    }
    if (!driving || drive.time <= run.turn_seconds + 0.3 + 1e-9) {
      run.heading = drive.pose.yaw;
    }
    if (driving && !run.reached) {
      run.offset = std::max(run.offset, route_error(route, drive.pose));
    }
    if (run.reached || (driving && distance(drive.pose, start) >= 1.0)) {
      // The robot has come to rest by the time a goal counts as reached.
      run.seconds = drive.time;
      break;
    }
  }
  if (run.reached) {
    run.heading = drive.pose.yaw;
  }
  run.turned = drive.turned;
  return run;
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
  // the nearer one. The cheaper way between the walls lies behind that wall from there.
  std::vector<std::array<double, 2>> walls;
  for (int i = 0; i <= 40; ++i) {
    walls.push_back({1.5 + 0.05 * i, 0.37});
    walls.push_back({1.5 + 0.05 * i, -0.53});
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
        (at.x > 1.5 && at.x < 3.5 && at.y > 0.37 && point.x > 1.5 && point.x < 3.5 &&
        point.y < 0.37);
      }
    }));
  EXPECT_FALSE(crossed);
  EXPECT_GT(closest, lethal_distance);
  EXPECT_GT(widest, 0.37 + lethal_distance);
  EXPECT_LT(distance(pose, route.back()), 0.11);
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
  // Somebody stands in front of the robot, within its margin. The robot cannot back away.
  const std::vector<std::array<double, 2>> bystander{{0.47, 0.03}};
  const auto costmap = margin_costmap(bystander);
  Settings settings;
  MppiCore controller(settings);
  controller.set_route(straight_route(3.0));
  Pose pose;
  ASSERT_GT(costmap(pose).margin, 0.0);
  for (int cycle = 0; cycle < 40; ++cycle) {
    EXPECT_FALSE(controller.solve(pose, {}, costmap));
    EXPECT_TRUE(std::none_of(
        controller.sample_costs().begin(), controller.sample_costs().end(),
        [](double cost) {return std::isfinite(cost);}));
  }
  // The next solve after the bystander has left drives on. Nothing waits or has to be reset.
  const auto free = margin_costmap({});
  const auto result = controller.solve(pose, {}, free);
  ASSERT_TRUE(result);
  EXPECT_GT(result->command.v, 0.0);
  EXPECT_TRUE(drive(controller, pose, 60.0, free, [](const Pose &, const VOmega &) {}));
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

  // Straight ahead of it every way leads closer, and the robot does not move.
  const auto ahead = run({0.45, 0.15});
  EXPECT_FALSE(ahead.reached);
  EXPECT_EQ(ahead.pose.x, 0.0);
  EXPECT_EQ(ahead.pose.yaw, 0.0);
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
SensorlessDrive sensorless_drive(const Pose & start, double hold = 0.85)
{
  SensorlessDrive drive(start);
  drive.hold = hold;
  return drive;
}

TEST(UnicycleMppi, EndsATurnInPlaceWhereTheRobotComesToRest)
{
  // The route leads away at an angle to the heading, so the robot turns in place first. A wheel
  // start takes 0.85 s as a rule and twice as long now and then.
  const auto route = straight_route(4.0);
  const auto settings = identified_turns();
  for (const double hold : {0.85, 1.7}) {
    for (const double yaw : {-1.0, -1.57, 2.6, 3.1}) {
      const auto run = turn_on_sensorless_drive(
        settings, route, sensorless_drive({0.0, 0.0, yaw}, hold), true);
      EXPECT_TRUE(run.drove) << yaw;
      // With the wheel speeds of the drive the turn ends within three degrees of the route,
      // in one go, whatever the start of the wheels took.
      EXPECT_LT(std::abs(run.heading), 0.05) << yaw << " after a start of " << hold;
      EXPECT_EQ(run.turns, 1);
      EXPECT_LT(run.offset, 0.03);
      const auto before = turn_on_sensorless_drive(
        settings, route, sensorless_drive({0.0, 0.0, yaw}, hold), false);
      EXPECT_TRUE(before.drove);
      if (hold == 0.85) {
        // It also goes on a quarter of a second sooner or more: the wheel targets tell when
        // the wheels are to stand, before the poses show it.
        EXPECT_LT(run.turn_seconds, before.turn_seconds - 0.25) << yaw;
      }
    }
  }
  // Without them a turn follows the poses, which are late, and ends where they are within
  // 22.5 degrees of the route. While the chassis still holds the start speed, that is early.
  const auto early = turn_on_sensorless_drive(
    settings, route, sensorless_drive({0.0, 0.0, -1.0}, 1.7), false);
  EXPECT_GT(std::abs(early.heading), 0.15);
}

TEST(UnicycleMppi, TurnsAtTheWheelSpeedLimitAndStillEndsAtTheTarget)
{
  const auto route = straight_route(4.0);
  auto settings = identified_turns();
  for (const double yaw : {-1.0, -1.57, 2.6, 3.1}) {
    settings.max_angular_speed = 1.0;
    const auto slow = turn_on_sensorless_drive(
      settings, route, sensorless_drive({0.0, 0.0, yaw}), true);
    // The wheel speed limit allows 2.02 rad/s. A stop from there runs on by a radian.
    settings.max_angular_speed = 2.02;
    const auto fast = turn_on_sensorless_drive(
      settings, route, sensorless_drive({0.0, 0.0, yaw}), true);
    EXPECT_TRUE(fast.drove);
    EXPECT_LT(std::abs(fast.heading), 0.05) << yaw;
    EXPECT_EQ(fast.turns, 1);
    EXPECT_LE(fast.fastest, 2.02 * 0.28 / 0.287 + 1e-6);
    if (std::abs(yaw) > 2.0) {
      // A turn of more than a right angle gets to the limit and is over much sooner.
      EXPECT_GT(fast.fastest, 1.9);
      EXPECT_LT(fast.turn_seconds, slow.turn_seconds - 0.5) << yaw;
    } else {
      // A shorter one is over before the wheels are far past their start speed.
      EXPECT_LT(fast.turn_seconds, slow.turn_seconds + 0.05) << yaw;
    }
  }
  // A turn that follows the poses runs past the target at that rate and has to turn back.
  const auto before = turn_on_sensorless_drive(
    settings, route, sensorless_drive({0.0, 0.0, 2.6}), false);
  EXPECT_GE(before.reversals, 1);
}

TEST(UnicycleMppi, TurnsToTheGoalYawInOneTurn)
{
  for (const double top : {1.0, 2.02}) {
    auto settings = identified_turns();
    settings.max_angular_speed = top;
    for (const double yaw : {0.4, 1.0, 2.0, 3.0, -2.5}) {
      const std::vector<Pose> route{{0.0, 0.0, 0.0}, {0.0, 0.0, yaw}};
      const auto run = turn_on_sensorless_drive(settings, route, sensorless_drive({}), true);
      EXPECT_TRUE(run.reached) << yaw;
      EXPECT_LT(std::abs(wrap(run.heading - yaw)), 0.05) << yaw << " at up to " << top;
      EXPECT_EQ(run.turns, 1) << yaw;
      EXPECT_NEAR(run.turned, std::abs(yaw), 0.06);
      if (top == 1.0 && std::abs(yaw) >= 1.0) {
        // A turn that follows the poses stops when they are within the tolerance of the goal
        // and comes to rest at its far edge.
        const auto before = turn_on_sensorless_drive(
          settings, route, sensorless_drive({}), false);
        EXPECT_TRUE(before.reached);
        EXPECT_GT(std::abs(wrap(before.heading - yaw)), 0.1) << yaw;
      }
    }
  }
}

TEST(UnicycleMppi, KeepsToATurnOfARobotThatDiffersFromItsValues)
{
  const auto route = straight_route(4.0);
  const auto turn = [&](const Settings & settings, SensorlessDrive drive) {
      double worst = 0.0;
      for (const double yaw : {-0.9, -1.57, 2.6}) {
        for (const double hold : {0.85, 1.4}) {
          drive.pose = {0.0, 0.0, yaw};
          drive.observations = {{0.0, drive.pose}};
          drive.delivered = {0.0, drive.pose};
          drive.hold = hold;
          const auto run = turn_on_sensorless_drive(settings, route, drive, true);
          EXPECT_TRUE(run.drove);
          EXPECT_EQ(run.turns, 1);
          worst = std::max(worst, std::abs(run.heading));
        }
      }
      return worst;
    };
  for (const double top : {1.0, 2.02}) {
    auto settings = identified_turns();
    settings.max_angular_speed = top;
    // ESCs that take twice as long to stop a wheel, or hardly any time.
    SensorlessDrive drive({});
    drive.brake = 0.24;
    drive.stop_dead = 0.06;
    EXPECT_LT(turn(settings, drive), 0.09);
    drive.brake = 0.02;
    drive.stop_dead = 0.0;
    EXPECT_LT(turn(settings, drive), 0.05);
    // A floor on which the robot turns on another track.
    drive = SensorlessDrive({});
    drive.turn_track = 0.30;
    EXPECT_LT(turn(settings, drive), 0.05);
    drive.turn_track = 0.275;
    EXPECT_LT(turn(settings, drive), 0.05);
    // Poses that arrive later or sooner. Their stamps tell how old they are.
    drive = SensorlessDrive({});
    drive.pose_latency = 0.25;
    EXPECT_LT(turn(settings, drive), 0.05);
    drive.pose_latency = 0.05;
    EXPECT_LT(turn(settings, drive), 0.05);
    // Wheels that slow down more slowly than the controller is told get the turn to its end
    // a little later.
    settings.wheel_decel_limit = 0.8 * 0.264;
    EXPECT_LT(turn(settings, SensorlessDrive({})), 0.05);
    // Without the values of a recording the turn ends on the wheel speeds and the age of the
    // poses alone.
    settings = identified_turns();
    settings.max_angular_speed = top;
    settings.turn_track_width = settings.turn_start_delay = 0.0;
    settings.turn_stop_delay = settings.turn_stop_angle = 0.0;
    EXPECT_LT(turn(settings, SensorlessDrive({})), 0.08);
  }
}

TEST(UnicycleMppi, FollowsTheMeasuredPoseAgainWhenTheReportsOfTheDriveEnd)
{
  auto settings = identified_turns();
  MppiCore controller(settings);
  controller.set_route(straight_route(4.0));
  SensorlessDrive drive({0.0, 0.0, 2.6});
  bool drove = false;
  double fastest_command = 0.0;
  for (int tick = 0; tick < 200 && !drove; ++tick) {
    const double command_time = drive.time + SensorlessDrive::compute;
    const auto result = controller.solve(
      drive.delivered.pose, drive.velocity, {}, Timing{drive.delivered.time, command_time});
    ASSERT_TRUE(result);
    controller.command_sent(result->command, command_time);
    drive.send(result->command, command_time);
    drove = result->command.v > 0.0;
    if (drive.time > 1.5) {
      fastest_command = std::max(fastest_command, std::abs(result->command.omega));
    }
    for (int i = 0; i < 50; ++i) {
      drive.step(0.001);
      // The state of the chassis stops arriving a second into the turn.
      if (i % 20 == 19 && drive.time < 1.0) {
        controller.wheels_reported(drive.targets(), drive.held(), drive.time);
      }
    }
  }
  // The turn goes on by the poses, which slows it down toward the target, and ends.
  EXPECT_TRUE(drove);
  EXPECT_LT(std::abs(drive.pose.yaw), 0.45);
  EXPECT_NEAR(fastest_command, 1.0, 1e-9);

  // Reports that are not numbers, and ones from before the last, are left out or start anew.
  MppiCore other(settings);
  other.set_route(straight_route(4.0));
  other.wheels_reported({std::nan(""), 0.0}, false, 0.0);
  other.wheels_reported({0.0, 0.0}, false, 5.0);
  other.wheels_reported({-0.0754, 0.0754}, true, 4.0);
  const auto first = other.solve({0.0, 0.0, 2.6}, {}, {}, Timing{4.0, 4.01});
  ASSERT_TRUE(first);
  // The wheels of this report turn, so the robot is not at rest yet for a turn to begin.
  EXPECT_EQ(first->command.omega, 0.0);
  EXPECT_THROW(
    MppiCore([] {auto bad = identified_turns(); bad.turn_stop_angle = -0.1; return bad;} ()),
    std::invalid_argument);
}

TEST(UnicycleMppi, EndsATurnBeforeItRunsOnIntoAnObstacle)
{
  // The route leaves to the left, and a post stands where the front of the body would swing to.
  std::vector<Pose> route;
  for (int i = 0; i <= 50; ++i) {
    route.push_back({0.0, 0.04 * i, pi / 2.0});
  }
  // The body is within the margin of the post at headings of 0.94 rad and more. The way
  // around the post leads off to the left of it, and the robot starts 1.2 rad before the
  // margin, so it is up to speed when it gets there.
  const auto beside = margin_costmap({{0.20, 0.50}});
  const Pose start{0.0, 0.0, -0.3};
  ASSERT_TRUE(std::isfinite(beside(start).collision));
  ASSERT_EQ(beside({0.0, 0.0, 0.9}).margin, 0.0);
  ASSERT_GT(beside({0.0, 0.0, 1.0}).margin, 0.0);
  const auto blocked = [&](double top, bool report) {
      auto settings = identified_turns();
      settings.max_angular_speed = top;
      MppiCore controller(settings);
      controller.set_route(route);
      SensorlessDrive drive(start);
      double deepest = 0.0;
      double fastest = 0.0;
      for (int tick = 0; tick < 160; ++tick) {
        const double command_time = drive.time + SensorlessDrive::compute;
        const auto result = controller.solve(
          drive.delivered.pose, drive.velocity, beside, Timing{drive.delivered.time, command_time});
        // Without a way that keeps clear the node sends a stop.
        const VOmega command = result ? result->command : VOmega{};
        if (report) {
          EXPECT_EQ(command.v, 0.0);  // The way round stays shut, so the robot does not drive.
        }
        controller.command_sent(command, command_time);
        drive.send(command, command_time);
        for (int i = 0; i < 50; ++i) {
          drive.step(0.001);
          if (report && i % 20 == 19) {
            controller.wheels_reported(drive.targets(), drive.held(), drive.time);
          }
          deepest = std::max(deepest, beside(drive.pose).margin);
          fastest = std::max(fastest, drive.yaw_rate());
        }
      }
      return std::tuple{deepest, drive.pose.yaw, fastest};
    };
  // The robot stops short of the margin of the post, at the top rate of the controller and at
  // the one that the wheel speed limit allows, from which it runs on for most of a radian.
  for (const double top : {1.0, 2.02}) {
    const auto [deepest, yaw, fastest] = blocked(top, true);
    EXPECT_EQ(deepest, 0.0) << top;
    EXPECT_GT(yaw, 0.0) << top;
    EXPECT_LT(yaw, 0.94) << top;
    EXPECT_GT(fastest, top == 1.0 ? 0.9 : 1.2) << top;
  }
  // A turn that looks three steps ahead of a late pose runs on into the margin at that rate.
  EXPECT_GT(std::get<0>(blocked(2.02, false)), 0.0);
}
}  // namespace
}  // namespace mppi_unicycle
