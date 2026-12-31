# 🧭 Navigation

The autonomy stack's orchestrator: turns goals and waypoint missions
into safe velocity commands, coordinating planning, tracking,
avoidance and recovery.

## Files

| File | Purpose |
|---|---|
| `navigation_manager.py` | Top-level orchestrator + closed-loop state machine |
| `navigation_controller.py` | Pure-pursuit tracker with slowdown & goal alignment |
| `navigation_state.py` | Mission state machine with guarded transitions |
| `waypoint_manager.py` | Ordered waypoints, reach detection, looping |
| `waypoint_follower.py` | Waypoint missions on the controller (with stall detection) |
| `route_manager.py` | Named reusable routes, YAML round-trip |
| `navigation_config.py` | Aggregate `NavigationConfig` (+ YAML loader) |
| `navigation_utils.py` | Path progress/lookahead/tolerance helpers |

## State machine

```
IDLE ──> PLANNING ──> FOLLOWING ──> GOAL_REACHED ──> IDLE
           │  ▲          │  ▲
           │  │          │  └──obstacle──> AVOIDING (emergency)
           └──┼──────────┘      │
              └────stuck──── RECOVERING (reverse, then replan)
```

## Quick start

```python
from autonomous.navigation import NavigationManager, NavigationConfig
from autonomous.mapping import OccupancyGrid
from autonomous.localization import Pose, Twist

nav = NavigationManager(NavigationConfig())
nav.set_map(grid)                 # occupancy grid from the mapping stack
nav.go_to(4.0, -2.0, yaw=1.57)    # goal position + final heading

# control loop (pose from localization)
while True:
    command = nav.update(pose, twist, tracks=tracked_obstacles)
    chassis.drive(command.linear, command.angular)   # your driver layer
    if command.done:
        break
```

Waypoint missions and routes:

```python
from autonomous.navigation import Waypoint

nav.follow_waypoints([Waypoint.at(1, 1), Waypoint.at(4, 1),
                      Waypoint.at(4, -2, yaw=0.0)])
nav.route_manager.add_route("patrol", [Waypoint.at(0, 0), Waypoint.at(5, 0)])
nav.follow_route("patrol")
print(nav.status())
```

## Safety layers

Each `update()` cycle runs, in order:

1. goal/waypoint reach checks,
2. the avoidance controller (emergency stop has absolute priority),
3. replan on deviation or blockage (throttled),
4. a stuck watchdog that reverses and replans.
