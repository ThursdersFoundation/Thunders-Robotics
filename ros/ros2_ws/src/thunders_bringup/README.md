# thunders_bringup

One-stop bring-up for the whole Thunders ROS 2 stack.

## Launch files

| Launch | Contents |
| --- | --- |
| `bringup.launch.py` | Everything: description publisher, robot orchestration, hardware **or** simulation (via `use_sim:=true`), sensors, optional navigation (`start_navigation:=true`) |
| `hardware.launch.py` | `thunders_hardware` bridges (serial + optional CAN) and `thunders_control` nodes |
| `simulation.launch.py` | Serial bridge with the built-in mock firmware + control nodes — no hardware needed |
| `sensors.launch.py` | `robot_state_publisher` (TF frames) + the `thunders_sensors` stack |

## Configuration

| File | Purpose |
| --- | --- |
| `config/robot.yaml` | Frames, drive limits, battery thresholds, startup policy |
| `config/ekf.yaml` | robot_localization dual-EKF (odom + map instances) |
| `config/nav2_params.yaml` | Copy of the navigation master params (kept in sync) |

## Utilities

```bash
ros2 run thunders_bringup system_check.py --duration 5.0
```

Measures topic rates (`/scan`, `/imu/data`, `/odom`, `/motor_status`,
`/robot_state`, `/sensor_status`), validates the robot state, the battery and
the sensor health, then prints a PASS/FAIL table and exits non-zero on any
failure — use it as a pre-flight gate after boot.

## Typical commands

```bash
# Desk test without any hardware
ros2 launch thunders_bringup bringup.launch.py use_sim:=true

# Real robot with navigation
ros2 launch thunders_bringup bringup.launch.py start_navigation:=true

# Watch the pipeline
ros2 run rqt_graph rqt_graph
```
