#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# CAN bridge: direct SocketCAN link to the Arduino Mega 2560 motor controller.
# Mirrors firmware/stm32/Middlewares/Communication/Inc/can_protocol.h:
#   500 kbit/s, 0x100 commands (master -> nodes), 0x200/0x2FF telemetry,
#   0x300+ fault events. Uses socket.AF_CAN (no python-can dependency).

"""SocketCAN bridge node for the Thunders Arduino motor controller."""

from __future__ import annotations

import socket
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Range
from std_msgs.msg import Float32MultiArray, Int32MultiArray, String, UInt32

from thunders_interfaces.msg import MotorCommand, MotorStatus
from thunders_hardware.protocol import (
    body_to_wheels,
    CAN_ID_MOTOR_ENABLE,
    CAN_ID_MOTOR_VELOCITY,
    CAN_ID_MOTOR_PWM,
    CAN_ID_MOTOR_CURRENT,
    CAN_ID_MOTOR_ENCODERS0,
    CAN_ID_MOTOR_ENCODERS1,
    CAN_ID_SENSOR_DISTANCES,
    CAN_ID_SENSOR_IMU,
    CAN_ID_SENSOR_POWER,
    CAN_ID_ACT_STATUS,
    CAN_ID_FAULT_BASE,
    CAN_PWM_SCALE,
    CAN_VEL_SCALE,
    CAN_DPS_SCALE,
    CAN_YAW_SCALE,
)

QOS_CONTROL = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

ULTRASONIC_FRAMES = ["ultrasonic_front", "ultrasonic_right",
                     "ultrasonic_back", "ultrasonic_left"]
WHEEL_RADIUS = 0.04  # m, 80 mm omni wheels


class CanBridge(Node):
    """Sends wheel targets on 0x100 and publishes Arduino telemetry."""

    def __init__(self) -> None:
        super().__init__("can_bridge")

        self.declare_parameter("can_channel", "can0")
        self.declare_parameter("publish_motor_status", False)
        self.declare_parameter("comm_timeout_sec", 1.0)

        self._channel = str(self.get_parameter("can_channel").value)
        self._publish_status = bool(self.get_parameter("publish_motor_status").value)
        self._comm_timeout = float(self.get_parameter("comm_timeout_sec").value)

        self._sock = None
        self._io_lock = threading.Lock()
        self._last_rx_monotonic = 0.0
        self._stop_requested = False
        self._last_enable_sent = None

        # Aggregated telemetry buffers (filled by the reader thread)
        self._encoders = [0, 0, 0, 0]
        self._pwm = [0.0, 0.0, 0.0, 0.0]
        self._current = [0.0, 0.0, 0.0, 0.0]
        self._distances_mm = [0, 0, 0, 0]

        self.pub_encoders = self.create_publisher(
            Int32MultiArray, "hardware/can_encoders", QOS_SENSOR)
        self.pub_distances = self.create_publisher(
            Float32MultiArray, "hardware/can_distances_m", QOS_SENSOR)
        self.pub_range_front = self.create_publisher(
            Range, "hardware/ultrasonic_front", QOS_SENSOR)
        self.pub_faults = self.create_publisher(
            UInt32, "hardware/can_fault_bits", QOS_SENSOR)
        self.pub_motor_status = self.create_publisher(
            MotorStatus, "motor_status", QOS_SENSOR)
        self.pub_text = self.create_publisher(String, "hardware/text_log", QOS_SENSOR)
        self.pub_connected = self.create_publisher(
            UInt32, "hardware/can_connected", QOS_SENSOR)

        self.sub_motor_cmd = self.create_subscription(
            MotorCommand, "motor_command", self._on_motor_command, QOS_CONTROL)

        self.create_timer(0.1, self._watchdog)
        self._reader = threading.Thread(
            target=self._reader_loop, name="can-reader", daemon=True)
        self._reader.start()
        self.get_logger().info("can_bridge started on %s (500 kbit/s)", self._channel)

    # ------------------------------------------------------------------ #
    # SocketCAN IO
    # ------------------------------------------------------------------ #
    def _open_socket(self) -> bool:
        if self._sock is not None:
            return True
        try:
            sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            sock.bind((self._channel,))
        except OSError as exc:
            self.get_logger().debug("cannot bind %s: %s", self._channel, exc)
            return False
        with self._io_lock:
            self._sock = sock
        self.get_logger().info("SocketCAN bound to %s", self._channel)
        return True

    def _reader_loop(self) -> None:
        while not self._stop_requested and rclpy.ok():
            if not self._open_socket():
                time.sleep(1.0)
                continue
            try:
                frame = self._sock.recv(16)  # can_frame: id u32 + dlc u8 + pad + data
            except OSError:
                time.sleep(0.1)
                continue
            self._last_rx_monotonic = time.monotonic()
            self._handle_can_frame(frame)

    def _send_can(self, can_id: int, data: bytes) -> bool:
        """Send an 8-byte classic CAN frame."""
        if len(data) > 8:
            raise ValueError("CAN payload limited to 8 bytes")
        dlc = len(data)
        padded = bytes(data) + b"\x00" * (8 - dlc)
        # struct can_frame: can_id (u32, EFF/RTR flags zero), dlc u8, pad, data
        raw = struct.pack("<IB3x8s", can_id, dlc, padded)
        with self._io_lock:
            if self._sock is None:
                return False
            try:
                self._sock.send(raw)
                return True
            except OSError as exc:
                self.get_logger().error("CAN send failed: %s", exc)
                return False

    # ------------------------------------------------------------------ #
    # Command path (ROS -> CAN)
    # ------------------------------------------------------------------ #
    def _on_motor_command(self, msg: MotorCommand) -> None:
        if msg.mode == MotorCommand.MODE_WHEEL_VELOCITY:
            wheel_linear = [v * WHEEL_RADIUS for v in msg.wheel_velocity]
        elif msg.mode == MotorCommand.MODE_BODY_VELOCITY:
            wheel_linear = list(body_to_wheels(
                msg.body_velocity[0], msg.body_velocity[1], msg.body_velocity[2]))
        else:
            self.get_logger().warning("MODE_DIRECT_PWM not supported on CAN; ignored")
            return

        raw = struct.pack(
            "<4h",
            *[_clamp_i16(int(round(v * CAN_VEL_SCALE))) for v in wheel_linear])
        self._send_can(CAN_ID_MOTOR_VELOCITY, raw)

        if msg.enable != self._last_enable_sent:
            self._send_can(CAN_ID_MOTOR_ENABLE, bytes([1 if msg.enable else 0]))
            self._last_enable_sent = msg.enable

    # ------------------------------------------------------------------ #
    # Telemetry path (CAN -> ROS)
    # ------------------------------------------------------------------ #
    def _handle_can_frame(self, frame: bytes) -> None:
        can_id = struct.unpack("<I", frame[:4])[0] & 0x7FF
        dlc = frame[4]
        data = frame[8:8 + dlc]

        if can_id in (CAN_ID_MOTOR_ENCODERS0, CAN_ID_MOTOR_ENCODERS1):
            ticks = struct.unpack("<ii", data[:8])
            if can_id == CAN_ID_MOTOR_ENCODERS0:
                self._encoders[0], self._encoders[1] = ticks
            else:
                self._encoders[2], self._encoders[3] = ticks
            arr = Int32MultiArray()
            arr.data = list(self._encoders)
            self.pub_encoders.publish(arr)

        elif can_id == CAN_ID_MOTOR_PWM:
            self._pwm = [v / CAN_PWM_SCALE for v in struct.unpack("<4h", data[:8])]
            if self._publish_status:
                self._publish_status_msg()

        elif can_id == CAN_ID_MOTOR_CURRENT:
            self._current = [v / 1000.0 for v in struct.unpack("<4h", data[:8])]
            if self._publish_status:
                self._publish_status_msg()

        elif can_id == CAN_ID_SENSOR_DISTANCES:
            self._distances_mm = list(struct.unpack("<4H", data[:8]))
            arr = Float32MultiArray()
            arr.data = [d / 1000.0 for d in self._distances_mm]
            self.pub_distances.publish(arr)
            front = Range()
            front.header.stamp = self.get_clock().now().to_msg()
            front.header.frame_id = ULTRASONIC_FRAMES[0]
            front.radiation_type = Range.ULTRASOUND
            front.field_of_view = 0.26
            front.min_range = 0.02
            front.max_range = 4.5
            front.range = self._distances_mm[0] / 1000.0
            self.pub_range_front.publish(front)

        elif can_id == CAN_ID_SENSOR_IMU:
            yaw, gx, gy, gz = struct.unpack("<h3h", data[:8])
            self.get_logger().debug(
                "IMU yaw %.2f deg, gyro %.2f dps",
                yaw / CAN_YAW_SCALE, gz / CAN_DPS_SCALE)

        elif can_id == CAN_ID_SENSOR_POWER:
            mv, ma, temp = struct.unpack("<HHh", data[:6])
            self.get_logger().debug("power %d mV %d mA %.1f C", mv, ma, temp / 10.0)

        elif can_id == CAN_ID_ACT_STATUS:
            self.get_logger().debug("actuator status frame")

        elif CAN_ID_FAULT_BASE <= can_id < CAN_ID_FAULT_BASE + 0x100:
            code = struct.unpack("<H", data[:2])[0]
            self.get_logger().error("node fault 0x%03X code 0x%04X", can_id, code)
            self.pub_faults.publish(UInt32(data=code))
            text = String()
            text.data = f"can_fault node=0x{can_id:03X} code=0x{code:04X}"
            self.pub_text.publish(text)

    def _publish_status_msg(self) -> None:
        msg = MotorStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.enabled = self._last_enable_sent is True
        msg.pwm = list(self._pwm)
        msg.current = list(self._current)
        self.pub_motor_status.publish(msg)

    # ------------------------------------------------------------------ #
    def _watchdog(self) -> None:
        silent_for = time.monotonic() - self._last_rx_monotonic
        self.pub_connected.publish(
            UInt32(data=1 if (self._sock is not None
                              and silent_for < self._comm_timeout) else 0))

    def destroy_node(self) -> bool:
        self._stop_requested = True
        with self._io_lock:
            if self._sock is not None:
                self._sock.close()
                self._sock = None
        return super().destroy_node()


def _clamp_i16(value: int) -> int:
    return max(-32768, min(32767, value))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CanBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
