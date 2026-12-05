# Unicycle MPPI

The recorded-route controller takes a `FollowPath` action and a matching
`/reference_costmap` from the Misachiya navigation launch. It uses live
`map → base_link` TF and publishes `geometry_msgs/msg/TwistStamped` to
`/cmd_vel`. The action server stops the chassis on completion, cancellation,
stale localization or collision data. While the route is active and its inputs
are fresh, MPPI evaluates trajectories every control cycle. When no trajectory
keeps clear of the obstacles, it commands a
stop and solves again on the next cycle.

## Solver

The solver is the MPPI of the original `mppi_3d` package with the state
`(x, y, yaw)` and the two inputs `(v, omega)` of a unicycle:

1. The samples include the previous plan and a full stop. The rest perturb the previous
   plan or explore sustained arcs and turns followed by forward motion.
2. The rollouts run in parallel with OpenMP. Each one sums the stage cost, the
   input cost `lambda * (1 - alpha) * u' * inv(Sigma) * v` and the terminal cost.
3. MPPI averages the sampled inputs with weights
   `exp(-(cost - lowest cost) / lambda)`.
4. A Savitzky-Golay filter smooths the first command. The result is projected into
   the feasible wheel speeds and checked against the same rollout constraints.
   The lowest-cost feasible sample is used if the mean violates a constraint or
   projects to a stop that costs more than the sample's motion.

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
  `(v - wheel_speed_floor) / (track_width / 2)`. The optimizer samples forward,
  stopped and in-place turning inputs. A rollout decelerates both wheels before
  reversing a moving wheel.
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

Each rollout follows the recorded route or a D* Lite detour and checks its predicted footprint.

### D* Lite detours

Before sampling, the controller examines `detour_range` (2.5 m) ahead along the recorded
route. Where an obstacle adds cost, D* Lite searches a lattice with columns every 0.10 m
along the route and offsets every 0.05 m, up to `detour_max_offset` (1.0 m) on either side.
Set either parameter to zero to disable the search. MPPI keeps sampling every control cycle,
including when the search cannot find a way past an obstacle.

The lattice persists across solves. Changes in obstacle costs repair the affected part of
the search, and a cost for leaving the previous detour keeps the chosen side stable.
Lethal cells and obstacle margins cannot be entered. Within a margin, the controller keeps
its previous reference while MPPI evaluates ways out under the clearance rules below.

MPPI uses the detour for its heading, distance and terminal costs. Route progress and
no-detour constraints continue to use the recorded route. Before a no-detour interval the
search must rejoin the recorded line, and no detour is generated within the interval,
including its endpoints. The search can resume after the interval.

### Footprint and clearance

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
- **No trajectory.** When every sample is rejected, the command of
  that cycle is a stop. The next cycle solves again from where the robot is, and the robot
  drives on with the first one that finds a trajectory. Every 5 s the node warns `No trajectory keeps clear of the obstacles: ...`
  with the reason: every sampled trajectory runs into an obstacle, the robot stands within a
  margin and every sampled trajectory leads closer to an obstacle, or the robot stands on a
  lethal cell. A stationary robot keeps its route and MPPI continues solving while
  localization and the other navigation inputs remain fresh.

### No-detour zones

A `FollowPath` goal can carry `no_detour_zones` with `start_m` and `end_m` measured along
that goal's path. Both endpoints are included. These goals require a collision costmap.
Rollouts crossing a zone stay within `xy_goal_tolerance` of the recorded route. If the
robot begins outside that range, it can turn in place or move closer to the route. The
controller keeps evaluating rollouts as obstacles enter or leave the zone. D* Lite does
not generate detours within a zone, and a preceding detour rejoins the route before it.

### No-drive areas

A `FollowPath` goal can also carry `geometry_msgs/Polygon[] no_drive_zones`. Vertices
are map coordinates in the path frame; the final vertex joins the first implicitly.
Each polygon needs at least three finite, distinct neighboring vertices, nonzero area,
and no self intersections. Invalid polygons reject the goal. Concave polygons and either
winding are supported.

The polygon interior and boundary are hard constraints, independently of obstacle costmaps.
`no_drive_offsets` (by default `collision_offsets`) and `no_drive_radius` (0.4 m by default)
define circles covering the body. Set these to the body dimensions even when obstacle avoidance
is disabled. Every rollout checks the swept circles between prediction poses, including
rotation, and the replay of commands during actuator and pose latency is checked too. A
thin polygon between prediction poses cannot be crossed. The weighted and filtered MPPI
solution is checked again; only feasible controls can be selected.

D* Lite blocks both forbidden nodes and crossed edges, including sideways steps and the
connection from the current pose. It checks turn clearance at the ends of each edge and
can detour around a filled polygon without an obstacle costmap. No-detour intervals still
apply. If the robot already overlaps a forbidden area, or every sampled trajectory enters
one, the command is a stop and the next control cycle tries again. Polygons apply to each
goal independently, so callers must pass them again for approach and subsequent route sections.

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
- Route progress and goal completion use the measured pose. The predicted pose starts
  the rollouts.

Take the values from recorded wheel speeds, not from the drive configuration. If a limit is
uncertain, use the lower value: a limit that is too high leaves part of the swing, and one
that is too low only makes the plan more cautious.

## Visualization

While a route is followed, the node publishes in the `map` frame:

| Topic | Type | Content |
| --- | --- | --- |
| `/mpc/predicted_pose` | `geometry_msgs/msg/PoseStamped` | Pose the rollouts start from, stamped with the time the command reaches the wheels |
| `/mpc/optimal_traj` | `visualization_msgs/msg/MarkerArray` | Predicted poses of the optimal inputs as red arrows, and the D* Lite detour as a yellow line |
| `/mpc/sampled_traj` | `visualization_msgs/msg/MarkerArray` | Every sampled trajectory: blue for the samples that count, red for the ones rejected by a rollout constraint |
| `/mpc/calc_time` | `std_msgs/msg/Float32` | Duration of the last solve in milliseconds |

The marker arrays are built only while they have a subscriber.

The sampled trajectories are two `LINE_LIST` markers, one per color. Each sample is drawn
with `sampled_trajectory_points` segments (5) from the start of the rollouts to equally spaced
poses of its prediction, and the markers are published every `visualization_interval` (0.2 s).
With 512 samples this is 123 kB per message and 0.6 MB/s. One `LINE_STRIP` marker per sample
at the control rate takes 8.7 MB/s for all samples, and took 1.7 MB/s for the 100 best ones
that were published before.
