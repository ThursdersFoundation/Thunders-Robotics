# 🤖 Thunders Robotics — Autonomous Stack

A dependency-light autonomous navigation stack for differential-drive
robots: **mapping**, **localization**, **path planning**, **obstacle
avoidance** and a mission-level **navigation manager**, all in pure
Python (numpy is the only required dependency; matplotlib and PyYAML are
optional extras).

```
┌─────────────────────────────────────────────────────────────────┐
│                       navigation_manager                        │
│   mission state machine · waypoint routes · stuck recovery      │
└───────┬─────────────────┬──────────────────┬────────────────────┘
        │                 │                  │
┌───────▼──────┐  ┌───────▼────────┐  ┌──────▼───────────────┐
│ path_planning│  │   navigation   │  │   obstacle_avoidance │
│ A*·Dijkstra  │  │ pure pursuit   │  │ detect·track·predict │
│ RRT·RRT*     │  │ waypoints      │  │ DWA·field·VO·e-stop  │
│ local planner│  │ routes         │  │                      │
└───────┬──────┘  └───────┬────────┘  └──────┬───────────────┘
        │                 │                  │
┌───────▼─────────────────▼──────────────────▼───────────────┐
│                        mapping                              │
│   occupancy grid · log-odds map · SLAM · save/load         │
├─────────────────────────────────────────────────────────────┤
│                      localization                           │
│   odometry · KF · EKF · particle filter · sensor fusion     │
│   shared types: Pose · Twist · Point2D · SE(2) transforms   │
└─────────────────────────────────────────────────────────────┘
```

## Layout

| Directory | Contents |
|---|---|
| `localization/` | Pose estimation: odometry, KF/EKF, MCL, fusion, SE(2) math |
| `mapping/` | Occupancy mapping, log-odds grids, SLAM, persistence, viz |
| `path_planning/` | Global planners (A*, Dijkstra, RRT, RRT*), local planner, smoothing, validation |
| `obstacle_avoidance/` | Detection → tracking → classification → DWA / VO / potential fields / emergency stop |
| `navigation/` | Mission orchestration: state machine, pure pursuit, waypoints, routes |
| `config/` | YAML configuration (one file per subsystem) |
| `tests/` | Unit + closed-loop integration tests |

## Install & test

```bash
pip install numpy            # required
pip install pyyaml matplotlib  # optional: YAML configs, plots

# from this directory (Thunders_Robotics/):
python -m unittest discover -v     # or: pytest autonomous/tests -q
```

## Quick start

```python
from autonomous.localization import LocalizationManager, Pose, Twist
from autonomous.mapping import MapManager, MapBuilder, GridMap
from autonomous.navigation import NavigationManager, NavigationConfig

# --- perception side (run these at sensor rate) --------------------
loc = LocalizationManager()                     # EKF backend
mm = MapManager()                               # log-odds working map
mm.integrate_scan(loc.get_pose(), ranges, angles)   # each lidar sweep

# --- autonomy side (run at control rate) ---------------------------
nav = NavigationManager(NavigationConfig())
nav.set_map(mm.get_planning_grid(inflation_radius=0.4))
nav.go_to(4.0, -2.0, yaw=1.57)

command = nav.update(loc.get_pose(), loc.get_twist())
chassis.drive(command.linear, command.angular)  # your driver layer
```

Waypoint missions and named routes:

```python
from autonomous.navigation import Waypoint

nav.follow_waypoints([Waypoint.at(1, 1), Waypoint.at(4, 1),
                      Waypoint.at(4, -2, yaw=0.0)])
nav.route_manager.add_route("patrol", [Waypoint.at(0, 0),
                                       Waypoint.at(5, 0)], loop=True)
nav.follow_route("patrol")
print(nav.status())
```

With tracked obstacles (see `obstacle_avoidance/ObstacleTracker`), pass
them into the cycle and the manager plans around them, hands over to
DWA/VO when they loom, and emergency-brakes if they enter the stopping
corridor:

```python
tracks = tracker.update(detector.detect(ranges, angles, pose), dt)
command = nav.update(pose, twist, tracks=tracks)
```

## Behaviour guarantees (as tested)

* Plans around static walls (A* on an inflated grid, corner-cut-safe
  pure pursuit) and reaches goals with the full closed loop.
* Routes around **and** brakes for tracked obstacles: crossing dynamic
  obstacles engage VO/DWA; a blocker parked on the path is routed
  around by re-planning on a map with the tracks stamped in.
* Emergency stop latches when the stopping corridor (`v²/2a` + margin)
  is occupied, releases with hysteresis.
* Stuck watchdog + bounded recovery: 3 consecutive failed recoveries
  abort the mission to `ERROR` instead of looping forever.

## Configuration

Each subsystem has a dataclass config with the same defaults as its
YAML file in `config/`; load with e.g.
`NavigationConfig.from_yaml("autonomous/config/navigation.yaml")`.
Everything runs without the YAML files — they exist to be tuned on the
robot.

## Notes for integration

* Units: metres, radians, seconds. Angles wrapped to `[-π, π)`.
* Occupancy values follow ROS: `-1` unknown, `0` free, `100` occupied.
* `OccupancyGrid` bumps a `version` counter on mutations; caches (DWA
  safety fields) rebuild automatically. Avoid writing `grid.data`
  directly if you rely on those caches.
* The visualizers import matplotlib lazily; everything else works
  headless.
* Timer functions accept a `dt` argument for deterministic simulated
  time (used by the test suite); by default they use the wall clock.
