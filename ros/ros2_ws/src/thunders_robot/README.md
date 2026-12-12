# thunders_robot

Top level orchestration package for the Thunders Robotic omni-drive robot.

## What it does

| Node | Role |
| --- | --- |
| `robot_node` | Owns the state machine (BOOT / IDLE / TELEOP / AUTONOMOUS / SAFE_STOP / FAULT), gates `/cmd_vel` through the safety rules, applies velocity clamps and the 0.5 s command watchdog, broadcasts `/robot_state` at 20 Hz. |
| `robot_manager` | Sequences startup (waits for `/hardware_ready` from `thunders_hardware`), watches for latched faults, performs up to 3 automatic recovery attempts through `/robot/enable`, publishes `/manager_heartbeat` for `system_check.py`. |

## Services

| Service | Effect |
| --- | --- |
| `/robot/enable` | Clear soft faults and enter TELEOP (rejected while hard faults are latched) |
| `/robot/disable` | Return to IDLE (motors disabled) |
| `/robot/estop` | Latch the emergency stop, publish a disable command |
| `/robot/recover` | Manager-side recovery entry point |

## Topics

| Topic | Type | Direction |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | subscribe (from teleop or Nav2) |
| `/motor_command` | `thunders_interfaces/msg/MotorCommand` | publish (gated, MODE_BODY_VELOCITY) |
| `/motor_status` | `thunders_interfaces/msg/MotorStatus` | subscribe (fault bits) |
| `/sensor_status` | `thunders_interfaces/msg/SensorStatus` | subscribe (battery, faults) |
| `/robot_state` | `thunders_interfaces/msg/RobotState` | publish at 20 Hz |

## State machine rules

- `BOOT -> IDLE -> {TELEOP, AUTONOMOUS} -> {SAFE_STOP, FAULT}`
- Any non-zero fault bit drops the robot into SAFE_STOP; hard faults
  (`ESTOP_BUTTON`, `OVERCURRENT`, `WATCHDOG`) escalate to FAULT and can only be
  cleared by a firmware reset (ROS `clear_faults` is rejected).
- Velocity commands are clamped to 0.8 m/s linear, 1.5 rad/s angular and pass
  only in TELEOP/AUTONOMOUS with no latched faults.

## Quick start

```bash
ros2 launch thunders_robot robot.launch.py
ros2 service call /robot/enable std_srvs/srv/Trigger
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0}, angular: {z: 0.0}}"
```

## Tests

`test/test_robot_node.py` covers the transition table, fault latching, estop
gating and fault-name mapping; the node smoke test runs when `rclpy` is
available:

```bash
python3 -m pytest test/ -v
```
