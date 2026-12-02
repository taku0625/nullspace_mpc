#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <vector>

namespace mppi_unicycle
{
struct Pose
{
  double x{};
  double y{};
  double yaw{};
};

struct VOmega
{
  double v{};
  double omega{};
};

struct Settings
{
  int samples{512};
  int prediction_steps{25};
  double prediction_step{0.10};
  double exploration{0.1};  // Share of the samples drawn around zero instead of the last solution.
  double lambda{1.0};
  double alpha{0.975};  // Scales the input cost by lambda * (1 - alpha).
  std::array<double, 2> sigma{0.03, 0.25};
  bool reduce_computation{false};  // Draw the noise once and reuse it in every solve.
  double max_linear_speed{0.20};
  double max_angular_speed{1.0};
  double reference_speed{0.15};
  double track_width{0.28};
  double wheel_speed_limit{0.0};  // Maximum wheel tangential speed in m/s. Zero leaves it disabled.
  // Slowest tangential speed of a turning wheel in m/s. Above zero, every command either stops
  // both wheels or runs both at it or faster. The default is just above the 8 RPM start speed of
  // the sensorless Misachiya ESCs at the 0.09 m wheel radius: they trip their overspeed
  // protection on slower commands. Zero removes the floor.
  double wheel_speed_floor{0.0762};
  double xy_goal_tolerance{0.10};
  double yaw_goal_tolerance{0.15};
  double velocity_weight{110.0};
  double heading_weight{2.0};
  double distance_weight{16.0};
  double collision_weight{65.0};
  double terminal_weight{60.0};
  std::array<double, 2> control_change_weight{0.5, 0.5};
  bool use_sg_filter{true};  // Smooth the command with a Savitzky-Golay filter.
  int sg_filter_half_window_size{4};
  int sg_filter_poly_order{6};
  std::uint32_t random_seed{0};
  // Response of the drive between a sent command and the wheel speeds. A command reaches the
  // wheels after the dead time. The reference of each wheel then follows it within the
  // acceleration limit, and the wheel speed follows the reference with a first-order lag.
  // Zero leaves a part out. With all of them at zero the wheels follow a command at once.
  double actuator_dead_time{0.0};  // s
  double actuator_time_constant{0.0};  // s
  double wheel_accel_limit{0.0};  // m/s^2 of the wheel tangential speed while a wheel speeds up
  // m/s^2 while a wheel slows down. Zero takes the limit for speeding up. An ESC that ramps a
  // wheel up slowly and lets it slow down as fast as commanded needs a larger value here.
  double wheel_decel_limit{0.0};
  // Time in seconds for which the chassis keeps driving on its last command.
  double command_timeout{0.30};
  // Turns in place with a drive that reports its wheel speeds (wheels_reported()). The robot
  // does not stand where a stop command reaches it: after the stop delay the wheels slow down
  // within their limit to the floor speed, where sensorless ESCs take them over, and the robot
  // turns on by the stop angle until those have stopped them. A turn is ended early by that
  // much. The values come from a recording of turns in place. Zero leaves a part out.
  double turn_track_width{0.0};  // m on which the wheel speeds turn the robot. Zero: track_width.
  // Time in seconds for which a robot stands after its wheels were told to start, if it then
  // turned as their speeds say. An ESC takes that long to get a resting wheel to its speed.
  double turn_start_delay{0.0};
  double turn_stop_delay{0.0};  // s for which the robot turns on at its yaw rate
  double turn_stop_angle{0.0};  // rad from the yaw rate of the floor speed to rest
  // Detours around obstacles. With a costmap, the route up to detour_range ahead of the robot
  // is examined. Where it passes through collision cost, the robot follows it at lateral
  // offsets of up to detour_max_offset instead: outside the cost where there is room, through
  // the least cost in a narrow gap, and on the side taken before while both stay open. Zero in
  // either value follows the route as recorded.
  double detour_range{2.5};  // m
  double detour_max_offset{1.0};  // m
};

// Times of one solve in seconds on the clock of command_sent().
struct Timing
{
  double pose_time{};  // When the pose was measured.
  double command_time{};  // When the command of this solve is sent.
};

struct MapCost
{
  // Cost of the cell from 0 to 1. Infinite on a cell the robot must not be on, the cells of a
  // margin included.
  double collision{};
  std::optional<double> distance;  // Distance to the reference path. Taken from the route if unset.
  // Depth within the margin that is kept around an obstacle: above 0 at its edge up to 1 next
  // to the obstacle, and 0 outside of every margin. A robot outside of every margin enters
  // none. A robot that stands within one moves where it lies no deeper in a margin than it has
  // been since it came to stand there, which leaves it the way out. Where an obstacle came
  // closer to it after that, it moves only where every pose lies less deep than the one before.
  double margin{};
};

// The solver evaluates the rollouts in parallel and calls this from several threads at once.
using Costmap = std::function<MapCost(const Pose &)>;

struct Solution
{
  VOmega command;
  bool goal_reached{};
};

double wrap(double angle);
double distance(const Pose & a, const Pose & b);
Pose advance(const Pose & pose, const VOmega & input, double dt);

// Weights that give the value of a least-squares polynomial at the center of 2 * half_window + 1
// equally spaced samples.
std::vector<double> savitzky_golay_coefficients(int half_window, int order);

class MppiCore
{
public:
  explicit MppiCore(Settings settings);

  bool set_wheel_speed_limits(double minimum, double maximum);
  void set_route(std::vector<Pose> route);
  // Records a command sent to the chassis, zero commands included. Times must not decrease.
  void command_sent(const VOmega & command, double time);
  // Reports the speeds that the drive turns its wheels at: the left and the right tangential
  // speed in m/s, forward positive, at a time on the clock of command_sent(). `held` tells
  // that the drive keeps starting wheels at their start speed, whatever the command asks for.
  // With reports no older than a few control cycles, a turn in place follows them: the
  // heading counts as it is by now, later than the pose was measured, the turn ends where the
  // robot will stand after the stop, and the next maneuver begins as soon as the wheels are
  // told to rest. Without reports a turn follows the measured pose and velocity alone.
  void wheels_reported(const std::array<double, 2> & speed, bool held, double time);
  // Plans from the pose as if the wheels followed a command at once.
  std::optional<Solution> solve(
    const Pose & pose, const VOmega & measured, const Costmap & costmap);
  // Plans from the state predicted for the time the command starts to act on the wheels. The
  // recorded commands are replayed through the actuator response from the pose time until then.
  // The route progress, the goal and the maneuvers still follow the measured pose.
  std::optional<Solution> solve(
    const Pose & pose, const VOmega & measured, const Costmap & costmap, const Timing & timing);

  // Predictions of the latest solve(). They are empty when it returned without sampling.
  // The optimal trajectory starts at the pose the rollouts started from, which is the solved
  // pose or the one predicted from it, and continues with one pose per step. When every sample
  // was rejected it holds only that first pose, and the command of that cycle is a stop.
  const std::vector<Pose> & optimal_trajectory() const;
  // Collision-free sampled trajectories in order of increasing cost.
  std::vector<std::vector<Pose>> elite_trajectories(std::size_t count) const;
  // Every sampled trajectory, prediction_steps poses per sample, and the cost of each sample.
  // A sample that reaches a lethal cell has an infinite cost.
  const std::vector<Pose> & sampled_states() const;
  const std::vector<double> & sample_costs() const;
  // The stretch of the route ahead of the robot as the latest solve() followed it around
  // obstacles. Empty while the route is followed as recorded.
  std::vector<Pose> detour() const;
  double calculation_time_ms() const;

private:
  struct Segment
  {
    double x, y, dx, dy, length;
  };

  // The route as the cost function sees it during one solve.
  struct Tracking
  {
    bool rotate_only;
    bool goal_in_reach;
    Pose target;  // Route position one horizon ahead. It takes the role of the goal state.
    double lookahead;  // Distance along the route to the point that gives the reference direction.
    std::vector<Segment> window;  // Route segments within reach of the rollouts, in path order.
    bool detoured;  // The window is offset from the recorded route.
  };

  // Tangential speeds of the left and right wheel in m/s.
  struct Wheels
  {
    std::array<double, 2> reference{};  // Speeds the drive is ramping the wheels to.
    std::array<double, 2> speed{};
  };

  // State at the start of the rollouts.
  struct Start
  {
    Pose pose;
    Wheels wheels;
    bool wheels_modelled{};  // The rollouts move the wheels through the actuator response.
    double margin{};  // Depth of the pose within the margin of an obstacle.
  };

  struct SentCommand
  {
    double time;
    VOmega command;
  };

  struct WheelReport
  {
    double time;
    double yaw_rate;  // rad/s that the reported wheel speeds turn the robot at
    double turned;  // rad turned since the first report that is kept
    bool resting;  // Both wheels are told to stand.
    bool held;  // The drive keeps starting wheels at their start speed.
  };

  // What the reports of the drive say about a turn at the time of a solve.
  struct Turning
  {
    double yaw_rate;  // rad/s by now
    double turned;  // rad turned since the pose was measured
    bool resting;
    bool held;
    double standing;  // s for which the robot still stands after its wheels were told to start
    double age;  // s since the last report
  };

  Pose pose_at(double arc) const;
  void plan_detour(const Pose & pose, const Costmap & costmap, bool within_margin);
  void update_margin(const MapCost & here);
  double margin_limit() const;  // Deepest that a way may pass through a margin. Zero: not at all.
  double detour_offset(double arc) const;
  Pose followed_pose(double arc) const;  // The route pose with the detour applied.
  double project(const Pose & pose, double progress) const;
  void update_progress(const Pose & pose);
  VOmega limit(VOmega input, bool rotate_only) const;
  Tracking track(bool rotate_only, double progress) const;
  void sample_noise();
  bool wheels_modelled() const;
  VOmega drive(Wheels & wheels, const VOmega & command, double dt) const;
  std::optional<Start> predict(const Pose & pose, const Timing & timing) const;
  std::optional<Turning> turning(const Timing * timing) const;
  double turn_track() const;  // m on which the wheel speeds turn the robot
  // Yaw rate in rad/s to one side that a turn has a time from now, from the rate that the
  // drive reported last, while it is commanded the yaw rate `goal`.
  double turn_rate_after(const Turning & wheels, double rate, double goal, double time) const;
  // Angle in rad that the robot turns on by after a stop command at a yaw rate in rad/s.
  double run_on(double yaw_rate) const;
  // The cost of a step without its collision cost.
  double stage_cost(
    const Pose & state, double forward_speed, const VOmega & input, const VOmega & previous,
    const Tracking & tracking, const MapCost & map) const;
  double rollout(
    const Start & start, const VOmega * controls, Pose * states, const Tracking & tracking,
    const Costmap & costmap) const;
  VOmega smooth(const std::vector<VOmega> & controls);
  void reset();
  std::optional<Solution> optimize(
    const Pose & pose, const VOmega & measured, const Costmap & costmap, const Timing * timing);

  Settings settings_;
  std::uint64_t noise_draws_{};
  std::vector<Pose> route_;
  std::vector<double> arc_;
  double progress_{};
  // Lateral offsets of the followed route, left positive, at the arcs
  // (detour_first_ + i) * detour_spacing. Empty while the route is followed as recorded.
  std::vector<double> detour_;
  long detour_first_{};
  // With a wheel speed floor the robot drives forward or turns in place, and brakes in between.
  enum class Maneuver {drive, brake, turn};

  double wheel_min_speed_{};
  Maneuver maneuver_{Maneuver::drive};
  double turn_direction_{};
  bool turn_slowing_{};  // The turn is on its way down to the floor speed of the wheels.
  // Least depth in the margin of an obstacle that the robot has had since it came to stand in
  // one, and zero once it has left every margin.
  double margin_floor_{};
  int margin_free_solves_{};  // Solves in a row with the robot outside of every margin.

  // The sample buffers hold one row of prediction_steps entries per sample.
  std::vector<VOmega> noise_;
  std::vector<VOmega> controls_;
  std::vector<Pose> states_;
  std::vector<double> costs_;
  std::vector<VOmega> nominal_;  // Optimal input sequence of the previous solve.
  VOmega last_command_;
  std::vector<Pose> optimal_;
  std::vector<double> filter_coefficients_;
  std::vector<VOmega> filter_history_;  // Past filtered commands, oldest first.
  std::deque<SentCommand> sent_;  // Commands sent to the chassis, oldest first.
  std::deque<WheelReport> reports_;  // Wheel speeds reported by the drive, oldest first.
  double wheels_started_{-1e300};  // Time at which the wheels were last told to leave rest.
  double solved_{-1e300};  // Time of the command of the last solve with a timing.
  double solve_period_{};  // Time between the commands of the last two solves.
  double calculation_time_ms_{};
};
}  // namespace mppi_unicycle
