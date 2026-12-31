# 🛑 Obstacle Avoidance

Keeps the robot out of trouble: detects obstacles in laser scans,
tracks them across frames, classifies them (static/dynamic), predicts
collisions and computes safe velocity commands.  A dedicated emergency
stop sits above everything.

## Files

| File | Purpose |
|---|---|
| `obstacle_detector.py` | Adaptive-breakpoint clustering of laser scans |
| `obstacle_tracker.py` | Gated association + constant-velocity KF per track |
| `obstacle_classifier.py` | Static/dynamic (hysteresis) + size buckets |
| `collision_checker.py` | Footprint vs. grid / tracks; distance queries |
| `collision_prediction.py` | Closed-form TTC + timed-path risk list |
| `dynamic_window_approach.py` | DWA: velocity sampling in the dynamic window |
| `potential_field.py` | Attractive/repulsive steering + stuck detection |
| `velocity_obstacle.py` | VO for moving obstacles (sampling variant) |
| `emergency_stop.py` | Stopping-distance corridor, latched brake |
| `avoidance_controller.py` | Strategy dispatcher with command smoothing |
| `obstacle_config.py` | `ObstacleConfig` dataclass (+ YAML loader) |

## Pipeline

```
laser scan ──> detector ──> tracker ──> classifier ──┐
                                                     ├─> avoidance_controller ──> (v, w)
map (occupancy grid) ────────────────────────────────┘        │
                                                              └──> emergency stop (hard brake)
```

## Quick start

```python
from autonomous.obstacle_avoidance import (ObstacleDetector, ObstacleTracker,
                                           AvoidanceController)
from autonomous.localization import Pose, Twist, Point2D

detector = ObstacleDetector()
tracker = ObstacleTracker()
controller = AvoidanceController()

# each cycle (pose from localization, scan from the rangefinder)
detections = detector.detect(ranges, angles, pose=pose)
tracks = tracker.update(detections, dt=0.1)
command = controller.compute_command(
    pose, current_twist, goal=Point2D(3.0, 0.0), grid=grid, tracks=tracks)
```

## Strategy selection

| Situation | Strategy |
|---|---|
| Braking corridor occupied | **Emergency stop** (latched (0, 0)) |
| Moving obstacles tracked | **Velocity Obstacle** |
| Static map available | **DWA** (default) |
| No map at all | **Potential field** |

The emergency stop needs v²/2a + margin of clear corridor ahead at the
current speed; it latches until the corridor is clear with hysteresis.
