# Navigation

## Global planning

- `a_star` / `dijkstra` on occupancy grids: 4/8-connected, octile heuristic,
  corner cutting forbidden, endpoints validated.
- `rrt` / `rrt_star` for continuous circle-obstacle worlds; RRT* does
  choose-parent + rewiring inside `neighbor_radius`.
- `GridPlanner` bridges world <-> cells, inflates obstacles (binary
  dilation) and plans directly in metres.

## Local avoidance

- `PotentialField` — attractive well + repulsive shells with two practical
  fixes: a **goal-seeking vortex** (tangential sign chosen towards the goal,
  prevents the on-axis saddle) and a **quadratic goal fade** (repulsion must
  decay faster than attraction, prevents limit cycles) plus step shrink
  near the goal.
- `VelocityObstacleNavigator` — samples the velocity disc, rejects anything
  colliding with moving obstacles inside the horizon.
- `DynamicWindowApproach` — reachable `(v, w)` window, constant-command
  rollout, heading + clearance + speed score.

## Localization

- Wheel odometry: exact-arc differential drive; body-twist omni integration.
- `PoseEKF`: unicycle predict + position/heading updates (Joseph form).
- `ParticleFilter` / `MonteCarloLocalization`: systematic resampling; MCL
  weights particles with a beam model against `cast_ray` expectations.
- `EKFSLAM`: online SLAM with Mahalanobis data association; landmarks are
  initialised from the current pose estimate.

## Mapping

Log-odds `OccupancyGrid` with Bresenham free-space marking; `EKFSLAM` for
feature maps; `PointCloudMap` with grid-accelerated outlier filtering.

## Routes

`WaypointManager` (progress, tolerance, looping), `optimize_route`
(nearest neighbour + 2-opt), `PurePursuit` (`omega = 2 v sin(alpha) / L`
with in-place rotation when the target leaves the stable pursuit cone —
the follower target is always scanned *ahead* of the progress index to
avoid oscillating onto passed waypoints).
