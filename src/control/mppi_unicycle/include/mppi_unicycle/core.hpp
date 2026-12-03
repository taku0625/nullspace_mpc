#pragma once

#include "mppi_unicycle/d_star_lite.hpp"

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
  // Detours around obstacles. With a costmap, the route up to detour_range ahead of the robot
  // is examined. Where it passes through collision cost, D* Lite searches a way around it on
  // a lattice of positions up to detour_max_offset beside the route, and the robot follows
  // that way instead: outside the cost where there is room, through the least cost in a
  // narrow gap, and on the side taken before while both stay open. Zero in either value
  // follows the route as recorded.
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

struct RouteInterval
{
  double start, end;  // Meters along the route, including both endpoints.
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
  void set_route(std::vector<Pose> route, std::vector<RouteInterval> no_detour_zones = {});
  // Records a command sent to the chassis, zero commands included. Times must not decrease.
  void command_sent(const VOmega & command, double time);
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
  // The way around obstacles that the latest solve() followed instead of the route: from
  // beside the robot to where it is back on the route. Empty while the route is followed as
  // recorded.
  const std::vector<Pose> & detour() const;
  bool waiting_for_clear_route() const;
  // Nodes whose cost the search for that way worked out in the latest solve(). The first
  // search of a detour looks at many, and the ones after it repair what has changed.
  std::size_t detour_expansions() const;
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
    bool detoured;  // The window follows a way around obstacles instead of the recorded route.
  };

  // A node of the lattice that a detour is searched on: a sample of the route and a number of
  // steps beside it, to the left positive.
  struct DetourNode
  {
    long sample;
    int offset;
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

  Pose pose_at(double arc) const;
  bool protected_route_blocked(const Costmap & costmap, const MapCost & here) const;
  void plan_detour(const Pose & pose, const Costmap & costmap, bool within_margin);
  void follow_detour(std::vector<DetourNode> nodes);
  void clear_detour();
  void update_margin(const MapCost & here);
  double margin_limit() const;  // Deepest that a way may pass through a margin. Zero: not at all.
  Pose detour_pose(long sample, int offset) const;
  bool detoured(double from, double to) const;  // The detour leaves the route between the arcs.
  double detour_position(const Pose & pose) const;  // Length of the detour up to the pose.
  // The pose at a length along the detour and, behind its end, along the route.
  Pose followed_pose(double length) const;
  // The pose a distance ahead of a pose with the given route progress, on the way it follows.
  Pose pose_ahead(const Pose & pose, double progress, double distance) const;
  double project(const Pose & pose, double progress) const;
  void update_progress(const Pose & pose);
  VOmega limit(VOmega input, bool rotate_only) const;
  Tracking track(bool rotate_only, const Pose & pose, double progress) const;
  void sample_noise();
  bool wheels_modelled() const;
  VOmega drive(Wheels & wheels, const VOmega & command, double dt) const;
  std::optional<Start> predict(const Pose & pose, const Timing & timing) const;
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
  std::vector<RouteInterval> no_detour_zones_;  // Sorted and merged.
  double progress_{};
  bool waiting_for_clear_route_{};
  // The way around obstacles: its nodes from the one beside the robot on, their poses, and
  // the length of the way up to each of them. Empty while the route is followed as recorded.
  std::vector<DetourNode> detour_nodes_;
  std::vector<Pose> detour_;
  std::vector<double> detour_length_;
  // The search for that way. Its lattice starts at this sample of the route, and it lives
  // from the solve that finds cost on the route until the route is followed as recorded again.
  DStarLite detour_search_;
  long lattice_first_{};
  std::size_t detour_expansions_{};
  // With a wheel speed floor the robot drives forward or turns in place, and brakes in between.
  enum class Maneuver {drive, brake, turn};

  double wheel_min_speed_{};
  Maneuver maneuver_{Maneuver::drive};
  double turn_direction_{};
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
  double calculation_time_ms_{};
};
}  // namespace mppi_unicycle
