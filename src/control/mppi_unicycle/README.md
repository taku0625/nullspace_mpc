# Unicycle MPPI

The recorded-route controller takes a `FollowPath` action and a matching
`/reference_costmap` from the Misachiya navigation launch. It uses live
`map → base_link` TF and publishes `geometry_msgs/msg/TwistStamped` to
`/cmd_vel`. The action server stops the chassis on completion, cancellation,
stale localization or collision data, and loss of route progress. With a
collision costmap it leads the robot around obstacles on the route. The solver
runs in every control cycle. Where no trajectory keeps clear of the obstacles,
the command of that cycle is a stop, and the route goes on with the first
cycle that finds one.

## Solver

The solver is the MPPI of the original `mppi_3d` package with the state
`(x, y, yaw)` and the two inputs `(v, omega)` of a unicycle:

1. Gaussian noise is drawn for every sample and step. The samples add it to
   the solution of the previous cycle; the `exploration` share of them adds it
   to zero input.
2. The rollouts run in parallel with OpenMP. Each one sums the stage cost, the
   input cost `lambda * (1 - alpha) * u' * inv(Sigma) * v` and the terminal cost.
3. The noise of each sample is weighted by `exp(-(cost - lowest cost) / lambda)`
   and added to the previous solution.
4. A Savitzky-Golay filter over the past commands and the planned inputs
   smooths the command, and the inputs are limited.

`OMP_NUM_THREADS` sets the number of threads. The commands do not depend on it.

| Parameter | `mppi_3d` name |
| --- | --- |
| `samples`, `prediction_steps`, `prediction_step` | `num_samples`, `prediction_horizon`, `step_len_sec` |
| `exploration`, `lambda`, `alpha`, `sigma` | `param_exploration`, `param_lambda`, `param_alpha`, `sigma` |
| `reduce_computation` | `reduce_computation` |
| `reference_speed` | `reference_velocity` |
| `velocity_weight`, `heading_weight` | `weight_velocity_error`, `weight_angular_error` |
| `distance_weight`, `collision_weight` | `weight_distance_error_penalty`, `weight_collision_penalty` |
| `terminal_weight`, `control_change_weight` | `weight_terminal_state_penalty`, `weight_cmd_change` |
| `use_sg_filter`, `sg_filter_half_window_size`, `sg_filter_poly_order` | same names |

The wheel speeds of a differential drive are a linear function of `(v, omega)`,
so `control_change_weight` also covers `weight_vehicle_cmd_change`.

## Cost for a unicycle on a recorded route

The stage cost keeps the terms of `mppi_3d`: the speed along the reference
direction, the heading error to it, the distance to the path read from the
`distance_error` layer of the reference costmap, the collision cost and the
change of the inputs. The terminal cost is the squared distance to the goal
state. These parts differ:

- The reference direction points from the predicted pose to the route
  `2 * xy_goal_tolerance` ahead of its nearest route point, in path order. The
  `ref_yaw` layer holds the direction of the nearest segment of the whole
  recording. It is ambiguous where the recording passes a place twice, and it
  jumps at a corner recorded as a turn in place, where a unicycle would stop.
- The goal state of the terminal cost is the route position that the reference
  speed reaches within the horizon. Near the end of the route it is the goal.
- Within `xy_goal_tolerance` of the goal the heading error refers to the goal
  yaw, and the robot turns in place until it is within `yaw_goal_tolerance`.
- The inputs keep `v` between zero and `max_linear_speed`, `omega` within
  `max_angular_speed` and both wheels within `wheel_speed_limit`.
- With `wheel_speed_floor` above zero, a wheel either stands still or turns at
  the floor speed or faster. A sensorless ESC starts a wheel at its start
  speed and reverses it only from rest, so slower or alternating wheel
  commands are never sent. The robot drives forward with both wheels at the
  floor or faster, which limits the turn rate to
  `(v - wheel_speed_floor) / (track_width / 2)`. When the route ahead is more
  than 45 degrees off the heading, and at the goal yaw, it stops both wheels,
  turns in place and stops again before it drives on.
- A predicted pose on a cell that the robot must not be on rejects its sample.
  Without a collision costmap the action aborts when every sample is rejected.

## Obstacles

`collision_costmap_topic` names a `nav_msgs/msg/OccupancyGrid`. Without the topic the
controller does not look for obstacles.

| Cell | Meaning |
| --- | --- |
| 0 to 98 | Cost. It counts as `collision_weight * cost / 100` in every step of a rollout |
| 101 to 127 | Within the margin that is kept around an obstacle. 101 lies at its edge and 127 next to the obstacle |
| 99, 100, unknown, any other value, outside the grid | Lethal: the body would touch an obstacle from here, or nothing is known |

The original `mppi_3d` read the local costmap of `move_base`, which inflated the obstacles by
the radius of the robot, and it followed a path that a global planner had already laid around
them. Here the route is a recording, and nothing replans it. Three parts replace that:

- **Body.** `collision_offsets` lists distances along the body axis from the base frame. The
  costmap is looked up at each of these points of a predicted pose, and the largest cost
  counts. The costmap has to be inflated by the radius of a circle around each point, so that
  the circles cover the body. The default `[0.0]` looks only at the base frame.
- **Detour.** The collision cost alone does not take the robot around an obstacle on the
  route. Slowing down costs less than leaving the route, and at the wheel speed floor the
  robot cannot turn, so it stops in front of the obstacle. Before each solve the route up to
  `detour_range` ahead of the robot is therefore sampled every 0.1 m, and each sample may
  move sideways in steps of 0.05 m up to `detour_max_offset`. The cheapest sequence of
  offsets is followed instead of the recorded route: an offset costs its size, a cell with
  collision cost is charged steeply towards the lethal cost, lethal cells are not entered,
  and the offset changes by one step per sample at most, which gives ramps of 1 in 2. A
  term for the distance from the detour of the previous solve keeps the side once chosen.
  The detour starts beside the robot, at an offset the robot can reach sideways without
  crossing a lethal cell, so it never continues behind a wall the robot is passing.
  The detour passes outside the graded cost when there is room, through the middle of a
  gap that is too narrow for that, and around a gap that is narrower still. It returns to
  the route behind the obstacle and ends on the recorded goal. Where no way exists it leads
  as far as the robot can go. Without cost on the route the route is followed as recorded,
  and the commands are the same as without a costmap. Either parameter at zero switches the
  detours off.
- **Margin.** A robot outside of every margin enters none: a predicted pose in a margin
  rejects its sample, like one on a lethal cell. A robot that stands within a margin can leave
  it. Somebody stepped up to it, or stood behind it when the route was started. Its rollouts
  may pass through a margin where they lie no deeper in it than the robot has been since it
  came to stand there. Ways that lead away from the obstacle stay open, and ways that lead
  closer to it are rejected. A pose in a margin costs `collision_weight * (1 + depth)`, more
  than any cell outside of a margin, so the way out is taken.
  - The depth runs from 0 at the edge of the margin to 1 next to the obstacle. It is
    interpolated between the cells, and a position lies in a margin where the interpolated
    depth is above half of the smallest depth of a cell.
  - 15 % of the margin are allowed on top of the least depth so far. They cover the scatter of
    localization and of the cells, and the few millimetres by which a point of the body
    beside the base frame moves in a turn in place.
  - Where an obstacle comes closer after that, the robot moves only where every pose lies
    less deep than the one before. When it stands and the obstacle came closer by more than
    30 % of the margin, it starts from the depth it has now.
  - The margin counts as left when the robot has been out of it for 20 solves, one second
    at the default rate. Until then a pose may lie within the 15 % again, as it does at the
    edge of a margin.
  - Driving forward takes the robot away from what is behind it and beside its rear. From an
    obstacle in front of it the robot cannot back away, so it stands.
  - A costmap without the values 101 to 127 has no margin that could be left. On a lethal cell
    the robot does not move.
  - While the robot stands within a margin it keeps the detour it was following. A new one is
    planned from outside the margin.
- **Cost behind the robot.** Cost on the route that falls from the robot on, down to zero,
  comes from an obstacle behind or beside the robot. The robot leaves it by driving on, so it
  is no reason for a detour.
- **Turn in place.** A turn goes on while the poses of the next three prediction steps are
  ones the robot may be on, by the same rules as the rollouts.
- **No trajectory.** When every sample is rejected, or the turn in place is, the command of
  that cycle is a stop. The next cycle solves again from where the robot is, and the robot
  drives on with the first one that finds a trajectory. Nothing waits and nothing times out
  for an obstacle. Every 5 s the node warns `No trajectory keeps clear of the obstacles: ...`
  with the reason: every sampled trajectory runs into an obstacle, the robot stands within a
  margin and every sampled trajectory leads closer to an obstacle, or the robot stands on a
  lethal cell. `stall_timeout` (8 s) ends a route only when the robot does not move on
  commands that would move it.

While a detour is followed, the distance cost refers to the detour instead of the
`distance_error` layer, and the stops and turns in place refer to it as well. The route
progress and the goal still follow the recorded route.

The costmap must reach `hypot(detour_range + largest offset of collision_offsets,
detour_max_offset)` from the robot, or the part of a detour outside it counts as blocked. The
node warns when it is smaller. It also warns when `reference_speed` leaves less than
0.3 rad/s between the wheel speed limit and the wheel speed floor: the robot then has to slow
down for every turn and steers late around obstacles.

## Actuator response

By default the rollouts start at the latest pose and move the robot at the input speeds. A
drive that follows its commands late makes such a plan steer too long, and the heading swings
from side to side. Four parameters describe how the tangential speed of each wheel follows a
sent command. All are zero by default, which plans as before.

| Parameter | Unit | Meaning |
| --- | --- | --- |
| `actuator_dead_time` | s | Time from a sent command to the first reaction of the wheels |
| `wheel_accel_limit` | m/s^2 | Rate at which the drive ramps a wheel up to a faster command |
| `wheel_decel_limit` | m/s^2 | Rate at which it ramps a wheel down. Zero takes `wheel_accel_limit` |
| `actuator_time_constant` | s | First-order lag of the wheel speed behind that ramp |

The two limits differ on the Misachiya chassis: its ESCs speed a wheel up within their own
limit and let it slow down as fast as the host asks. A wheel that changes direction slows
down to rest within the one limit and speeds up within the other.

- The node hands every command it publishes to the solver, the stops outside a solve included.
  Before a solve the solver replays them through the response, from the time of the pose to
  the time its new command reaches the wheels, and starts the rollouts at the pose and wheel
  speeds this gives. The chassis stops on a command older than `command_timeout` (0.30 s), and
  so does the replay.
- `compensate_pose_age: true` takes the TF stamp as the time of the pose, so the replay also
  covers the delay of localization. Otherwise the pose counts as current.
- With a time constant or an acceleration limit, the rollouts move the wheels through the same
  response. The speed cost then uses the speed the robot reaches. The costs of the inputs stay
  on the inputs.
- The route progress, the goal and the stops still follow the measured pose, because a wrong
  prediction must not skip a corner or end the route early. Turns in place follow it as well,
  unless the chassis reports its wheel speeds ([Turns in place](#turns-in-place)).

Take the values from recorded wheel speeds, not from the drive configuration. If a limit is
uncertain, use the lower value: a limit that is too high leaves part of the swing, and one
that is too low only makes the plan more cautious.

## Turns in place

A robot on sensorless ESCs does not turn as a turn command says. Its wheels start from rest on
the schedule of the ESCs: the chassis holds them at their start speed for most of a second,
and sometimes for twice as long, whatever the command asks for. After a stop command the
wheels slow down within their limit to the start speed, where the ESCs take them over, and
the robot turns on meanwhile: by a quarter of a radian from 1 rad/s and by a radian from
2 rad/s. And the pose that shows all this is a fifth of a second old.

Without more to go on, a turn in place follows the measured pose: its yaw rate is three
times the heading error, between the rate of the floor speed and `max_angular_speed`, and it
stops when the pose is within 22.5 degrees of the route ahead, or within `yaw_goal_tolerance`
of the goal yaw. Where it comes to rest then depends on how fast it happened to be.

`wheel_state_topic` names the `misachiya_drive/msg/DriveState` of the chassis. With the
wheel targets it reports, a turn in place runs differently:

- **The heading counts as it is by now.** The targets tell how the robot has turned since the
  pose was measured, and at what rate it turns.
- **The turn ends where the robot will stand.** It runs at the top rate, comes down to the
  rate of the floor speed just before the target, and stops when the angle it turns on by
  after a stop is all that is left. A stop from the floor rate is exact to a few hundredths
  of a radian. One from a higher rate is not: the robot turns too far between two solves.
- **The next maneuver begins when the wheels are told to rest**, not when the poses show the
  robot standing. The chassis starts them once they stand.
- **The body is examined in the costmap as far as it will swing**: what it has turned since
  the pose, one more control cycle, and the angle it turns on by after a stop.
- A turn that ends within `yaw_goal_tolerance` of the goal yaw is not corrected while the
  pose that shows it there is still on its way.

| Parameter | Unit | Meaning |
| --- | --- | --- |
| `wheel_state_topic` | | Topic of the chassis state. Empty: turns follow the measured pose |
| `left_wheel_sign`, `right_wheel_sign` | | Sign of each wheel target for forward motion (1 and -1 by default) |
| `turn_track_width` | m | Track on which the wheel speeds turn the robot. Zero takes `track_width` |
| `turn_start_delay` | s | Time for which the robot stands after its wheels were told to start |
| `turn_stop_delay` | s | Time for which it turns on at its yaw rate after a stop command |
| `turn_stop_angle` | rad | Angle it turns on by from the rate of the floor speed to rest |

The four values come from a recording of turns in place (`identify_drive_response` of
misachiya_ws prints them). With all of them at zero a turn still ends on the wheel targets, the
age of the pose and `wheel_decel_limit`, within about 0.06 rad on a simulated Misachiya chassis.
Reports older than 0.3 s do not count, and the turn goes on by the measured pose.

With the stop anticipated, `max_angular_speed` can be as high as the wheel speed limit allows
(`wheel_speed_limit / (track_width / 2)`, which caps it in any case). That shortens turns of
more than a right angle. A turn of 45 degrees is over before the wheels are far past their
start speed, and takes as long as before.

## Visualization

While a route is followed, the node publishes in the `map` frame:

| Topic | Type | Content |
| --- | --- | --- |
| `/mpc/predicted_pose` | `geometry_msgs/msg/PoseStamped` | Pose the rollouts start from, stamped with the time the command reaches the wheels |
| `/mpc/optimal_traj` | `visualization_msgs/msg/MarkerArray` | Predicted poses of the optimal inputs as red arrows, and the detour that is followed as a yellow line (namespace `detour`) |
| `/mpc/sampled_traj` | `visualization_msgs/msg/MarkerArray` | Every sampled trajectory: blue for the samples that count, red for the ones rejected on a lethal cell |
| `/mpc/calc_time` | `std_msgs/msg/Float32` | Duration of the last solve in milliseconds |

The marker arrays are built only while they have a subscriber.

The sampled trajectories are two `LINE_LIST` markers, one per color. Each sample is drawn
with `sampled_trajectory_points` segments (5) from the start of the rollouts to equally spaced
poses of its prediction, and the markers are published every `visualization_interval` (0.2 s).
With 512 samples this is 123 kB per message and 0.6 MB/s. One `LINE_STRIP` marker per sample
at the control rate takes 8.7 MB/s for all samples, and took 1.7 MB/s for the 100 best ones
that were published before.
