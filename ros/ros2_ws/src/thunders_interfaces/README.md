# thunders_interfaces

Custom ROS 2 interface definitions shared by every Thunders Robotic package.

## Messages (`msg/`)

| Message | Purpose | Published on |
| --- | --- | --- |
| `MotorCommand` | Drive command: body velocity / wheel velocity / direct PWM + enable flag | `/motor_command` (gated) |
| `MotorStatus` | Per-wheel telemetry: measured speed, PWM, current, encoder ticks, fault bits | `/motor_status` |
| `SensorStatus` | Aggregated sensor health: imu/lidar/camera/gps/ultrasonic/battery ok flags, power | `/sensor_status` |
| `RobotState` | High level state machine: BOOT, IDLE, TELEOP, AUTONOMOUS, SAFE_STOP, FAULT | `/robot_state` |

## Services (`srv/`)

| Service | Purpose | Server |
| --- | --- | --- |
| `ResetOdometry` | Reset wheel odometry to a given pose | `thunders_control/odometry_controller` on `/reset_odometry` |
| `CalibrateSensor` | Trigger a calibration (`imu`, `ultrasonic`, `lidar`, `battery`) | `thunders_hardware/hardware_manager` on `/calibrate_sensor` |

## Actions (`action/`)

| Action | Purpose |
| --- | --- |
| `ExecuteMotion` | Hold a clamped body-frame velocity for a duration with progress feedback |

## Fixed-point contract with the firmware

The wire protocol between the SBC and the STM32F407 master scales values to
integers; these constants must never change on the ROS side without the same
change in `firmware/stm32/Middlewares/Communication/Inc/protocol.h`:

| Quantity | Scaling |
| --- | --- |
| velocity (m/s, rad/s) | `int16` x `1e-3` |
| angle (deg) | `int16` x `1e-2` |
| PID gains | `int32` x `1e-4` |
| temperature (degC) | `int16` x `1e-1` |

Wheel order is always **FL, FR, RL, RR** (omni-X geometry, rollers at 45 deg).
