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
  turns in place and stops again before it drives on. The solves of that time
  sample no trajectories. [Turn in place](#turn-in-place) describes the turn.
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
  robot cannot turn, so it stops in front of the obstacle. Where the route up to
  `detour_range` ahead of the robot has collision cost, D* Lite therefore searches a way
  around it, up to `detour_max_offset` beside the route, and the robot follows that way
  instead of the recorded route. [Detour search](#detour-search) describes it. Without cost
  on the route the route is followed as recorded, and the commands are the same as without
  a costmap. Either parameter at zero switches the detours off.
- **Margin.** A robot outside of every margin enters none: a predicted pose in a margin
  rejects its sample, like one on a lethal cell. A robot that stands within a margin can leave
  it. Somebody stepped up to it, or stood behind it when the route was started, or an
  obstacle came up so close in front of it that it could not stop before the margin. Its
  rollouts may pass through a margin where they lie no deeper in it than the robot has been
  since it came to stand there. Ways that lead away from the obstacle stay open, and ways
  that lead closer to it are rejected. A pose in a margin costs `collision_weight * (1 + depth)`, more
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
  - A robot that is being stopped when it comes into a margin rolls on into it. The depth
    counts from where it comes to rest, not from where it crossed the edge. Otherwise the
    15 % would not cover the few centimetres by which a turn in place can bring the front of
    the body closer to the obstacle before it takes it away.
  - The margin counts as left when the robot has been out of it for 20 solves, one second
    at the default rate. Until then a pose may lie within the 15 % again, as it does at the
    edge of a margin.
  - Driving forward takes the robot away from what is behind it and beside its rear. From an
    obstacle in front of it the robot cannot back away. It turns in place, which takes its
    front away from the obstacle, and leaves the margin on the way that the detour search
    finds from there. Where the turn would take the body deeper into a margin, it stands.
  - A costmap without the values 101 to 127 has no margin that could be left. On a lethal cell
    the robot does not move.
  - The detour is searched in every solve, also for a robot within a margin. It used to be
    kept as it was from outside the margin. That detour started where the robot no longer
    was, and the robot turned towards it and back to the route in turn.
- **Cost behind the robot.** Cost on the route that falls from the robot on, down to zero,
  comes from an obstacle behind or beside the robot. The robot leaves it by driving on, so it
  is no reason for a detour.
- **Turn in place.** A turn goes on while the poses of the next three prediction steps are
  ones the robot may be on, by the same rules as the rollouts. [Turn in place](#turn-in-place)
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

### Detour search

The way around obstacles is searched with D* Lite (S. Koenig and M. Likhachev, "D* Lite",
AAAI 2002) on a lattice that follows the route.

- **Lattice.** The route has a column of nodes every 0.1 m, and a column has a node every
  0.05 m across the route, up to `detour_max_offset` on both sides.
- **Steps.** A way leads from a node to the next column, at the same offset or one node
  aside, which gives ramps of 1 in 2. It can also step sideways within a column, and it never
  leads back along the route. The robot stops and turns in place before and after steps
  sideways, so such a step counts 20 times its length. It is taken only where no ramp leads
  on, as with an obstacle right in front of the robot.
- **Headings.** The robot drives a step to the next column heading along the route, and a
  step sideways turned a quarter to that side. A node is looked up in the costmap with each
  of these three headings and has a weight for each. A step is taken with the weight that the
  node it enters has for the heading of the step. The robot turns to that heading on the node
  it leaves, so a step also needs that node to be one the robot may stand on with the
  heading. With the heading of the route alone, a robot close in front of an obstacle found
  no way: every node beside it had the front of the body in the margin. Turned to the side,
  the front points away from the obstacle.
- **Cost.** A way costs the length of each step times the weight of the node it enters.
  The cheapest way is followed.

  | Part of the weight | Effect |
  | --- | --- |
  | 1 | The length of the way counts |
  | 10 for each metre of offset from the route | The way returns to the route behind an obstacle |
  | `31 * cost / (1 - cost)` for a collision cost from 0 to 1 | The way passes outside the graded cost when there is room, through the middle of a gap that is too narrow for that, and around a gap that is narrower still |
  | 8 for each metre away from the detour of the solve before | The way keeps the side once chosen while both stay open |

  The robot must not stand on a lethal cell, and a robot outside of every margin enters
  none. For a robot that stands within a margin, a node may lie in a margin as deep as the
  rollouts may. Its weight is then 2000 at the edge of the margin and 4000 next to the
  obstacle, above every node outside of a margin, so the way leaves the margin where it can.
- **Start.** The way starts at the node beside the robot. The robot may take a step with the
  heading it has, within 45 degrees, from wherever it stands. For a step with another heading
  it has to turn there first. Every node after the start is one that may be entered, so the
  way never continues behind a wall the robot is passing.
- **Range.** The nodes up to `detour_range` ahead of the robot take their cost from the
  costmap in every solve. The lattice is four ranges long. Its nodes behind the examined
  range count as free until the robot gets there, as unknown ground does in D* Lite, so a
  way goes on behind the range and returns to the route there. At the last sample of the
  route a way arrives only on the route: the route ends where it was recorded.
- **Repair.** D* Lite searches from the far end of the lattice back to the robot and keeps
  the cost to arrive from every node it has looked at. In the next solve it works out again
  only the costs that a changed node or the new place of the robot reaches. The search starts
  with the first solve that finds cost on the route and ends when the route is free and the
  robot is back on it. A new lattice is laid when the examined range reaches the end of the
  one before. In the test with one obstacle 2 m ahead, the first search works out the cost of
  about 1100 nodes. While the obstacle stands still, nine solves in ten work out none. With
  the obstacle seen 4 cm to either side from solve to solve, a solve works out about 270.
- **No way.** Where no way arrives behind the obstacles, the detour leads to the farthest
  sample of the route that the robot can get to. With an obstacle on the route in front of a
  blocked passage, the robot passes the obstacle and stops in front of the passage.

With the default parameters a detour has 41 offsets, and the costmap is looked up at
41 * 26 nodes with three headings each in every solve while a detour is searched. `test/test_d_star_lite.cpp` compares
the search with Dijkstra's algorithm on random lattices.

The costmap must reach `hypot(detour_range + largest offset of collision_offsets,
detour_max_offset)` from the robot, or the part of a detour outside it counts as blocked. The
node warns when it is smaller. It also warns when `reference_speed` leaves less than
0.3 rad/s between the wheel speed limit and the wheel speed floor: the robot then has to slow
down for every turn and steers late around obstacles.

## Turn in place

With a wheel speed floor the robot stops and turns in place when the way ahead lies more
than 45 degrees off its heading, and at the goal yaw. The way ahead is the route, or the
detour while one is followed, 0.2 m ahead of the robot.

- The robot is stopped first. When both wheels are slower than half the floor speed, it
  turns towards the way ahead, at three times the remaining angle in rad/s, between the turn
  rate of the floor speed and `max_angular_speed`. The direction is kept for the whole turn.
- The turn ends, with a stop, when the way ahead lies within 22.5 degrees of the heading or
  the heading has passed it. If it then lies more than 22.5 degrees off, the robot turns
  again, in the direction that is shorter now.
- With `wheel_decel_limit` or `wheel_accel_limit` set, the turn rate is also limited to the
  rate from which the wheels come to rest at the target: `sqrt((a t)^2 + 2 a e) - a t` for
  the remaining angle `e`, 80 % of the deceleration `a` of the turn that the wheel limit
  gives, and the time `t` from the pose to the command plus `actuator_dead_time` and
  `actuator_time_constant`. Without that limit a turn at 1.33 rad/s with wheels that slow
  down at 0.264 m/s^2 and poses 0.2 s old passed its target by more than 22.5 degrees, the
  robot turned back, passed it again, and went on turning left and right. Simulated on the
  slow drive of the tests, one turn of 162 degrees took 7 turns back without the limit and
  none with it.
- The solves that stop and turn the robot sample no trajectories. `/mpc/optimal_traj` then
  holds only the detour, `/mpc/predicted_pose` the measured pose, and the node logs
  `The way ahead lies more than 45 degrees off the heading: the robot stops and turns in
  place` when it starts. The detour is searched in these solves as in every other.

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
- The route progress, the goal and the stops and turns in place still follow the measured
  pose, because a wrong prediction must not skip a corner or end the route early.

Take the values from recorded wheel speeds, not from the drive configuration. If a limit is
uncertain, use the lower value: a limit that is too high leaves part of the swing, and one
that is too low only makes the plan more cautious.

## Visualization

While a route is followed, the node publishes in the `map` frame:

| Topic | Type | Content |
| --- | --- | --- |
| `/mpc/predicted_pose` | `geometry_msgs/msg/PoseStamped` | Pose the rollouts start from, stamped with the time the command reaches the wheels. While the robot stops for a turn in place and turns, no rollouts start, and it is the measured pose |
| `/mpc/optimal_traj` | `visualization_msgs/msg/MarkerArray` | Predicted poses of the optimal inputs as red arrows, and the detour that is followed as a yellow line (namespace `detour`). The detour is also published while the robot turns in place |
| `/mpc/sampled_traj` | `visualization_msgs/msg/MarkerArray` | Every sampled trajectory: blue for the samples that count, red for the ones rejected on a lethal cell |
| `/mpc/calc_time` | `std_msgs/msg/Float32` | Duration of the last solve in milliseconds |

The marker arrays are built only while they have a subscriber.

The sampled trajectories are two `LINE_LIST` markers, one per color. Each sample is drawn
with `sampled_trajectory_points` segments (5) from the start of the rollouts to equally spaced
poses of its prediction, and the markers are published every `visualization_interval` (0.2 s).
With 512 samples this is 123 kB per message and 0.6 MB/s. One `LINE_STRIP` marker per sample
at the control rate takes 8.7 MB/s for all samples, and took 1.7 MB/s for the 100 best ones
that were published before.
