# 📍 Localization

Estimates the robot pose (`x, y, θ`) in a fixed world frame by fusing
wheel odometry with absolute corrections (GPS-like position fixes and
range/bearing landmarks).

## Files

| File | Purpose |
|---|---|
| `localization_manager.py` | Façade wiring odometry + estimator backend + corrections |
| `odometry.py` | Differential-drive wheel odometry integration |
| `dead_reckoning.py` | Velocity-only propagation with a drift estimate |
| `sensor_fusion.py` | Inverse-covariance Gaussian fusion + complementary filter |
| `kalman_filter.py` | Generic linear KF and a [x, y, vx, vy] preset |
| `extended_kalman_filter.py` | Generic EKF + unicycle [x, y, θ] EKF |
| `particle_filter.py` | Monte-Carlo localization with systematic resampling |
| `pose_estimator.py` | Shared types (`Pose`, `Twist`, `Point2D`) and multi-source fusion |
| `coordinate_transform.py` | SE(2) transforms, angle utilities, quaternion/yaw conversion |
| `localization_config.py` | `LocalizationConfig` dataclass (+ YAML loader) |

## Quick start

```python
from autonomous.localization import LocalizationManager, LocalizationConfig, Pose

loc = LocalizationManager(LocalizationConfig(estimator="ekf"))
loc.reset(Pose(0.0, 0.0, 0.0))

# every control cycle
loc.update_odometry(v=0.4, w=0.05, dt=0.02)
# whenever a fix arrives
loc.update_position_fix(2.1, 0.3, sigma=0.2)
# whenever a known landmark is observed
loc.update_landmark(range=1.2, bearing=0.4, landmark_xy=(3.0, 1.0))

pose = loc.get_pose()
print(pose, loc.get_uncertainty())
```

## Choosing a backend

| Backend | When to use |
|---|---|
| `ekf` | Default. Smooth, cheap, works well with odometry + one absolute source. |
| `particle` | Multi-modal belief (kidnapped robot, ambiguous landmarks). |
| `dead_reckoning` | No absolute sensors at all; drift estimate tells you when to distrust it. |

## Conventions

* Right-handed planar frames, `θ = 0` points along `+x`, CCW positive.
* `Twist.linear` is forward speed (m/s), `Twist.angular` yaw rate (rad/s).
* All angles in radians, wrapped to `[-π, π)`.
