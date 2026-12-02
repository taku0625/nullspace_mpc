# Unicycle MPPI

The recorded-route controller takes a `FollowPath` action and a matching
`/reference_costmap` from the Misachiya navigation launch. It uses live
`map → base_link` TF and publishes `geometry_msgs/msg/TwistStamped` to
`/cmd_vel`. The action server stops the chassis on completion, cancellation,
stale localization or collision data, and loss of route progress. With a
collision costmap it adds obstacle costs to the sampled trajectories while
tracking the recorded reference route. The solver
runs in every control cycle. Where no trajectory keeps clear of the obstacles,
the command of that cycle is a stop, and the route goes on with the first
cycle that finds one.

The route path stamp is the minimum reference version for that action. The reference
costmap is generated from the current passage of the route, cropped around its progress.
Newer versions move that reference window while the action continues. A delayed grid older
than the accepted grid or the action's initial reference version is ignored. A return starts
with its own reference version, so the outbound grid cannot supply its distance or yaw costs.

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

- As in the original Nullspace MPC, each predicted pose reads the reference direction from
  the `ref_yaw` layer using nearest-cell interpolation. The heading error is wrapped to
  `[-pi, pi]`. The velocity term uses `v * cos(yaw - ref_yaw)` for the unicycle, which has no
  lateral velocity, and the heading term uses the squared error to `ref_yaw`. Undefined yaw
  cells and positions outside the grid contribute neither of these two terms. The core's
  standalone API keeps its route lookahead fallback when no yaw grid is supplied.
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
them. Here the reference route is a recording and is never replanned or offset. Obstacle costs
change the weights of the sampled trajectories, using the same MPPI update as without
obstacles. A route blocked beyond what the samples can avoid can leave the robot stopped.

The collision checks account for the body and the margin around obstacles:

- **Body.** `collision_offsets` lists distances along the body axis from the base frame. The
  costmap is looked up at each of these points of a predicted pose, and the largest cost
  counts. The costmap has to be inflated by the radius of a circle around each point, so that
  the circles cover the body. The default `[0.0]` looks only at the base frame.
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

The distance cost refers to the `distance_error` layer, and the velocity and heading costs
refer to the `ref_yaw` layer, both evaluated at each predicted pose. The terminal target,
progress, stops and ESC turns in place follow the recorded route. At the goal the requested
goal yaw takes precedence over `ref_yaw` so the unicycle can complete its final turn.

The costmap must contain the predicted poses and every point of `collision_offsets`; a pose
outside it counts as blocked. The node warns when `reference_speed` leaves less than
0.3 rad/s between the wheel speed limit and the wheel speed floor: the robot then has to slow
down for every turn.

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
| `/mpc/predicted_pose` | `geometry_msgs/msg/PoseStamped` | Pose the rollouts start from, stamped with the time the command reaches the wheels |
| `/mpc/optimal_traj` | `visualization_msgs/msg/MarkerArray` | Predicted poses of the optimal inputs as red arrows |
| `/mpc/sampled_traj` | `visualization_msgs/msg/MarkerArray` | Every sampled trajectory: blue for the samples that count, red for the ones rejected on a lethal cell |
| `/mpc/calc_time` | `std_msgs/msg/Float32` | Duration of the last solve in milliseconds |

The marker arrays are built only while they have a subscriber.

The sampled trajectories are two `LINE_LIST` markers, one per color. Each sample is drawn
with `sampled_trajectory_points` segments (5) from the start of the rollouts to equally spaced
poses of its prediction, and the markers are published every `visualization_interval` (0.2 s).
With 512 samples this is 123 kB per message and 0.6 MB/s. One `LINE_STRIP` marker per sample
at the control rate takes 8.7 MB/s for all samples, and took 1.7 MB/s for the 100 best ones
that were published before.
