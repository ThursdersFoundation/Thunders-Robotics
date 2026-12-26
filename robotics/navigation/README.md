# robotics/navigation

Perception, estimation and planning for the Thunders mobile robots.

## Layout

| Entry | Contents |
| --- | --- |
| `path_planning/` | A*, Dijkstra, RRT, RRT*, `GridPlanner` (world<->grid + inflation) |
| `obstacle_avoidance/` | potential fields, velocity obstacles, DWA |
| `localization/` | wheel odometry, particle filter, EKF / `PoseEKF`, MCL |
| `mapping/` | log-odds occupancy grid, ray-casting mapper, EKF-SLAM, point clouds |
| `route_management/` | waypoint manager, NN + 2-opt route optimizer, pure pursuit |
| `sensors/` | lidar / IMU / GPS processing, sensor fusion |
| `path_planning.py`, `obstacle_avoidance.py`, `localization.py` | facade re-exports |

## Recommended pipeline

```
sensors (lidar/imu/gps) -> sensors/ processing
   |
localization (odom + EKF + MCL)        mapping (occupancy / SLAM)
   |                                        |
path_planning (global)  <-  route_management (order + pure pursuit)
   |
obstacle_avoidance (local, reactive) -> (v, omega) -> control/
```
