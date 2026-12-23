# Thunders Robotic — ROS 2 Workspace

ROS 2 (Humble) software stack for the Thunders omni-drive robot. It talks to
the STM32F407 firmware over a serial link and can supervise the Arduino Mega
2560 motor controller over CAN, exactly following the firmware wire protocol.

## Packages

| Package | Type | Purpose |
| --- | --- | --- |
| `thunders_interfaces` | ament_cmake (rosidl) | Custom `MotorCommand` / `MotorStatus` / `SensorStatus` / `RobotState` messages, `ResetOdometry` / `CalibrateSensor` services, `ExecuteMotion` action |
| `thunders_hardware` | ament_python | `serial_bridge` (921600 baud to the STM32 master), `can_bridge` (SocketCAN to the Arduino), `hardware_manager` supervisor |
| `thunders_control` | ament_cmake (C++17) | Pure kinematics library + `velocity_controller` + `odometry_controller` (wheel odom → `/odom` + TF) |
| `thunders_robot` | ament_python | `robot_node` (state machine + `/cmd_vel` safety gate) and `robot_manager` (startup sequencing, recovery) |
| `thunders_sensors` | ament_python | IMU, lidar, camera, GPS and wheel+IMU fusion nodes |
| `thunders_description` | ament_cmake | URDF/Xacro model, STL meshes, RViz config, joint limits |
| `thunders_navigation` | ament_cmake | Nav2 params, test map, behavior tree, `save_map.py` |
| `thunders_bringup` | ament_cmake | Top-level launch files, EKF config, `system_check.py` |

## Data flow

```
                       /cmd_vel (teleop / Nav2)
                            |
                      robot_node (gate, clamps, watchdog)
                            |
                      /motor_command
              +-------------+-------------+
        serial_bridge             can_bridge (optional)
        (UART4 921600)            (SocketCAN 500 kbit/s)
              |                        |
        STM32F407 master         Arduino Mega 2560
        (1 kHz wheel PID)        (motor_controller node)
              |
        telemetry frames
              |
        /motor_status, /hardware/*  ->  odometry_controller -> /odom + TF
                                      ->  hardware_manager  -> /sensor_status
                                      ->  sensor_fusion_node -> /odom_fused
```

## Quick start

```bash
# 1. Build
./scripts/build.sh
source install/setup.bash

# 2. Desk test without hardware (mock firmware + control + sensors)
ros2 launch launch/simulation.launch.py

# 3. Real robot
ros2 launch launch/robot.launch.py

# 4. With navigation
ros2 launch launch/navigation.launch.py
#   (or simulated navigation: ros2 launch launch/navigation.launch.py use_sim:=true)

# 5. Health check
ros2 run thunders_bringup system_check.py
```

The `launch/` folder holds the three top-level entry points; each one is a
thin wrapper around `thunders_bringup/launch/bringup.launch.py`, which does
the actual assembly (description + robot + hardware/simulation + sensors).
The per-package launch files (`thunders_robot/launch/robot.launch.py`,
`thunders_bringup/launch/simulation.launch.py`,
`thunders_navigation/launch/navigation.launch.py`, ...) remain available for
finer-grained control.

## Layout

```
ros2_ws/
├── src/            8 ROS 2 packages (see table above)
├── launch/         robot.launch.py / simulation.launch.py / navigation.launch.py
├── scripts/        build.sh / test.sh / clean.sh
├── .repos          vcstool repositories file
├── .gitignore      ignores build/, install/, log/
├── build/ install/ log/    colcon output (generated)
└── README.md       this file
```

## Protocol fidelity

The ROS side mirrors the firmware byte-for-byte; the contract lives in
`thunders_hardware/thunders_hardware/protocol.py` and is unit-tested against
the firmware CRC vector (`"123456789"` → `0x29B1`):

- Frame: `0xA5 0x5A | type | len | payload | crc16_lo crc16_hi`
- CRC-16/CCITT-FALSE, little-endian payloads, 64-byte payload cap
- Scaling: velocity ×1e-3, angle ×1e-2, PID gains ×1e-4, temperature ×1e-1
- CAN ID map: `0x100` velocity, `0x101` enable, `0x200/0x201` encoders,
  `0x210` PWM, `0x211` current, `0x220` distances, `0x300+` faults

Changing any of these requires the same change in
`firmware/stm32/Middlewares/Communication/Inc/protocol.h`.

## Tests

```bash
./scripts/test.sh
# or run host tests without ROS:
python3 -m unittest discover -s src/thunders_hardware/test -v
python3 -m unittest discover -s src/thunders_sensors/test -v
```
