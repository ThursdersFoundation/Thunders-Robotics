# thunders_navigation

Nav2 stack configuration for the Thunders omni-drive robot.

## Layout

| Path | Purpose |
| --- | --- |
| `config/nav2_params.yaml` | Full Nav2 (Humble) parameters: BT navigator, DWB controller (holonomic: `vy` enabled), NavfnPlanner, costmaps, AMCL, velocity smoother |
| `config/map.yaml` | Map metadata for the packaged test map |
| `config/costmap_common.yaml` | Costmap layer tuning reference (kept in sync with nav2_params.yaml) |
| `config/planner.yaml` | Global planner tuning reference (+ Smac hybrid alternative) |
| `maps/test_map.pgm` + `maps/test_map.yaml` | 20 × 20 m test map @ 0.05 m/px (generated, rooms + pillars) |
| `behavior_trees/navigate_to_pose.xml` | Replan @ 1 Hz, costmap-clear recovery fallbacks (Spin / Wait / BackUp) |
| `scripts/save_map.py` | Saves an OccupancyGrid as PGM + YAML (`ros2 run thunders_navigation save_map.py`) |
| `launch/navigation.launch.py` | Starts all 9 Nav2 lifecycle nodes + the lifecycle manager |

## Omni-specific tuning

- DWB critics include `PathAlign`/`GoalAlign` with `vy_samples: 12` — the robot
  strafes, so the local planner exploits lateral motion instead of rotating first.
- Velocity smoother limits match the control stack: ±0.8 m/s in x/y, ±1.5 rad/s yaw,
  2.0 m/s² / 6.0 rad/s² accelerations.
- Local costmap fuses `/scan` (RPLidar A1M8, 0.15–12 m) and the front HC-SR04
  (`/hardware/ultrasonic_front`) for close-range blind spots.
- Footprint simplified to `robot_radius: 0.25 m` (circumscribed radius of the
  0.36 × 0.34 m chassis).

## Quick start

```bash
ros2 launch thunders_navigation navigation.launch.py
# Send a goal (or use RViz "2D Goal Pose")
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 5.0, y: 3.0}}}}"

# Save a freshly SLAM-mapped area
ros2 launch slam_toolbox online_async_launch.py
ros2 run thunders_navigation save_map.py -m my_map
```
