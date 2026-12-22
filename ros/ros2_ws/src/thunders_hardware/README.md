# thunders_hardware

Hardware bridge layer between the SBC (ROS 2) and the Thunders firmware.

## Nodes

| Node | Role |
| --- | --- |
| `serial_bridge` | Talks to the **STM32F407 master** on UART4 @ **921600 baud** using the exact firmware wire format (`0xA5 0x5A` + CRC-16/CCITT-FALSE). Publishes `/hardware/odom_raw`, `/hardware/battery_state`, `/hardware/imu_raw`, `/hardware/scan_sectors`, `/hardware/encoders`, `/motor_status`, `/hardware/fault_bits`; forwards `/motor_command` as `MSG_CMD_VELOCITY` (0x10) + `MSG_CMD_ENABLE` (0x11). Services: `/hardware/ping`, `/hardware/reset`. |
| `can_bridge` | Optional **SocketCAN** (`can0`, 500 kbit/s) link to the Arduino Mega 2560 motor controller using the firmware CAN ID map (0x100 velocity, 0x101 enable, 0x200/0x201 encoders, 0x210 PWM, 0x211 current, 0x220 distances, 0x300+ faults). |
| `hardware_manager` | Aggregates health into `/sensor_status` + `/diagnostics` at 10 Hz, publishes `/hardware_ready` (used by `robot_manager`), forwards `/calibrate_sensor`, reacts to `/estop` by publishing a disable command. |

## Protocol fidelity

`thunders_hardware/protocol.py` is a dependency-free mirror of
`firmware/stm32/Middlewares/Communication/Inc/protocol.h`:

- CRC-16/CCITT-FALSE (`0x29B1` for `"123456789"`), little-endian payloads
- `ProtoOdom` 16 B, `ProtoStatus` 11 B packed, `ProtoImu` 12 B, `TLM_SCAN`
  16 sectors, `CAN_BRIDGE_TX/RX` 11 B — verified by `test/test_protocol.py`
- Scaling: velocity x1e-3, angle x1e-2, PID gains x1e-4, temperature x1e-1

## Bring-up

```bash
# Real hardware (serial link)
ros2 launch thunders_hardware hardware.launch.py

# With the Arduino CAN bridge too (SBC with SocketCAN)
sudo ip link set can0 up type can bitrate 500000
ros2 launch thunders_hardware hardware.launch.py use_can:=true
```

Configuration lives in `config/hardware.yaml`; set `allow_mock: true` to run
the stack on a desk with synthetic firmware telemetry.

## Data flow

```
STM32 UART4 --(0xA5 0x5A frames)--> serial_bridge --> /hardware/* topics
                                                        |
                                       hardware_manager --> /sensor_status
                                                          -> /hardware_ready
                                                          -> /diagnostics
/cmd_vel --> robot_node (gate) --> /motor_command --> serial_bridge --> CMD_VELOCITY
```
