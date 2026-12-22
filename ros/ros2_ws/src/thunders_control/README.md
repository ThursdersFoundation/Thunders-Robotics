# thunders_control

Control stack for the Thunders omni-drive platform (C++17, ament_cmake).

## Nodes

| Node | Role |
| --- | --- |
| `velocity_controller` | Shapes `/cmd_vel`: velocity clamps (0.8 m/s, 1.5 rad/s), acceleration ramps (2.0 m/s², 6.0 rad/s²), 0.5 s command timeout and `/estop` handling. Publishes `MotorCommand` (MODE_BODY_VELOCITY) on `/motor_command` at 50 Hz. The 1 kHz wheel PID loops run in the firmware; this node only shapes the setpoint. |
| `odometry_controller` | Integrates the measured wheel speeds from `/motor_status` through the forward kinematics, fuses the firmware IMU heading (authoritative while fresh, wheel-integrated yaw as fallback) and publishes `/odom` + TF `odom -> base_link` at 50 Hz. Service `/reset_odometry` (`thunders_interfaces/srv/ResetOdometry`). |

## Library

`DiffDriveController` (pure C++, no ROS dependencies) implements the exact
firmware omni-X kinematics:

```
FL = (vx + vy + wz*L) * s      FR = (vx - vy - wz*L) * s
RL = (vx - vy + wz*L) * s      RR = (vx + vy - wz*L) * s
s = 1/sqrt(2), L = Lx + Ly = 0.3 m, wheel radius 0.04 m
```

plus a differential-drive mode and a slew-rate/clamp helper. The header lives
in `include/thunders_control/` and is exported for other packages.

## Build + tests

```bash
colcon build --packages-select thunders_control
colcon test --packages-select thunders_control && colcon test-result --verbose
```

`test/test_diff_drive.cpp` checks translation, pure spin, forward/inverse
roundtrip, differential mode, slew limiting and the wheel-speed clamp against
the firmware reference values.
