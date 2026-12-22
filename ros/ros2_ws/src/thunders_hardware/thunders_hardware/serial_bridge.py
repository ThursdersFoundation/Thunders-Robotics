#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Serial bridge: SBC <-> STM32F407 master on UART4 @ 921600 baud, 8N1.
# Implements exactly the wire protocol of
# firmware/stm32/Middlewares/Communication (0xA5 0x5A frames, CRC-16/CCITT-FALSE).

"""Serial bridge node between the SBC and the STM32F407 master."""

from __future__ import annotations

import math
import struct
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import Bool, Float32MultiArray, Int32MultiArray, String, UInt32
from std_srvs.srv import Trigger

from thunders_interfaces.msg import MotorCommand, MotorStatus
from thunders_hardware.protocol import (
    ANGLE_SCALE,
    FrameParser,
    MsgType,
    build_frame,
    decode_encoders,
    decode_fault,
    decode_imu,
    decode_odom,
    decode_heartbeat,
    decode_power,
    decode_status,
    encode_enable,
    encode_velocity,
    wheels_to_body,
)

QOS_CONTROL = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

SCAN_SECTORS = 16


class SerialBridge(Node):
    """Publishes firmware telemetry as ROS messages, forwards drive commands."""

    def __init__(self) -> None:
        super().__init__("serial_bridge")

        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 921600)
        self.declare_parameter("reconnect_interval_sec", 2.0)
        self.declare_parameter("comm_timeout_sec", 2.0)
        self.declare_parameter("allow_mock", False)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("imu_frame", "imu_link")

        self._port = str(self.get_parameter("serial_port").value)
        self._baud = int(self.get_parameter("baudrate").value)
        self._reconnect = float(self.get_parameter("reconnect_interval_sec").value)
        self._comm_timeout = float(self.get_parameter("comm_timeout_sec").value)
        self._allow_mock = bool(self.get_parameter("allow_mock").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._imu_frame = str(self.get_parameter("imu_frame").value)

        # Serial link state (guarded by _io_lock)
        self._serial = None
        self._io_lock = threading.Lock()
        self._parser = FrameParser()
        self._last_rx_monotonic = 0.0
        self._last_enable_sent = None
        self._stop_requested = False

        # --- Publishers ----------------------------------------------------
        self.pub_odom = self.create_publisher(Odometry, "hardware/odom_raw", QOS_SENSOR)
        self.pub_battery = self.create_publisher(
            BatteryState, "hardware/battery_state", QOS_SENSOR)
        self.pub_imu = self.create_publisher(Imu, "hardware/imu_raw", QOS_SENSOR)
        self.pub_scan = self.create_publisher(
            LaserScan, "hardware/scan_sectors", QOS_SENSOR)
        self.pub_encoders = self.create_publisher(
            Int32MultiArray, "hardware/encoders", QOS_SENSOR)
        self.pub_motor_status = self.create_publisher(
            MotorStatus, "motor_status", QOS_SENSOR)
        self.pub_faults = self.create_publisher(UInt32, "hardware/fault_bits", QOS_SENSOR)
        self.pub_text = self.create_publisher(String, "hardware/text_log", QOS_SENSOR)
        self.pub_connected = self.create_publisher(Bool, "hardware/connected", QOS_SENSOR)

        # --- Subscriptions --------------------------------------------------
        self.sub_motor_cmd = self.create_subscription(
            MotorCommand, "motor_command", self._on_motor_command, QOS_CONTROL)
        self.sub_pid = self.create_subscription(
            Float32MultiArray, "hardware/set_pid", self._on_set_pid, QOS_CONTROL)

        # --- Services --------------------------------------------------------
        self.srv_ping = self.create_service(Trigger, "hardware/ping", self._on_ping)
        self.srv_reset = self.create_service(Trigger, "hardware/reset", self._on_reset)

        # --- Timers ----------------------------------------------------------
        self.create_timer(self._reconnect, self._reconnect_timer)
        self.create_timer(0.1, self._watchdog)

        self._reader_thread = threading.Thread(
            target=self._reader_loop, name="serial-reader", daemon=True)
        self._reader_thread.start()

        if self._allow_mock:
            self._mock_thread = threading.Thread(
                target=self._mock_loop, name="mock-firmware", daemon=True)
            self._mock_thread.start()
            self.get_logger().warn("mock firmware enabled: telemetry is synthetic")

        self.get_logger().info(
            "serial_bridge started on %s @ %d baud", self._port, self._baud)

    # ------------------------------------------------------------------ #
    # Serial IO
    # ------------------------------------------------------------------ #
    def _open_port(self):
        if self._serial is not None:
            return True
        try:
            import serial  # pyserial, declared as exec_depend

            ser = serial.Serial(self._port, self._baud, timeout=0.05)
            ser.reset_input_buffer()
            with self._io_lock:
                self._serial = ser
            self.get_logger().info("serial port %s opened", self._port)
            return True
        except Exception as exc:  # noqa: BLE001 - report any open failure
            self.get_logger().debug("cannot open %s: %s", self._port, exc)
            return False

    def _reader_loop(self) -> None:
        """Background thread: read bytes, parse frames, dispatch telemetry."""
        while not self._stop_requested and rclpy.ok():
            if not self._open_port():
                time.sleep(self._reconnect)
                continue
            try:
                with self._io_lock:
                    data = self._serial.read(256)
            except Exception:  # noqa: BLE001 - device may vanish under us
                self._close_port()
                continue
            if not data:
                continue
            self._last_rx_monotonic = time.monotonic()
            for byte in data:
                result = self._parser.feed(byte)
                if result is not None:
                    self._handle_frame(result[0], result[1])

    def _close_port(self) -> None:
        with self._io_lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:  # noqa: BLE001
                    pass
                self._serial = None
            self._parser.reset()

    def _write_frame(self, msg_type: int, payload: bytes) -> bool:
        """Serialize + transmit one frame; False when the link is down."""
        with self._io_lock:
            if self._serial is None:
                return False
            try:
                self._serial.write(build_frame(msg_type, payload))
                self._serial.flush()
                return True
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error("write failed: %s", exc)
                self._serial = None
                return False

    # ------------------------------------------------------------------ #
    # Frame handling
    # ------------------------------------------------------------------ #
    def _handle_frame(self, msg_type: int, payload: bytes) -> None:
        stamp = self.get_clock().now().to_msg()

        if msg_type == MsgType.TLM_ODOM:
            odom = decode_odom(payload)
            msg = Odometry()
            msg.header.stamp = stamp
            msg.header.frame_id = self._odom_frame
            msg.child_frame_id = self._base_frame
            msg.pose.pose.position.x = odom["x_m"]
            msg.pose.pose.position.y = odom["y_m"]
            msg.pose.pose.orientation = rpy_to_quat(0.0, 0.0, odom["theta_deg"])
            msg.twist.twist.linear.x = odom["v_mps"]
            msg.twist.twist.angular.z = odom["w_rps"]
            self.pub_odom.publish(msg)

        elif msg_type == MsgType.TLM_STATUS:
            status = decode_status(payload)
            battery = BatteryState()
            battery.header.stamp = stamp
            battery.voltage = status["battery_v"]
            battery.current = status["current_a"]
            battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
            self.pub_battery.publish(battery)
            self.pub_faults.publish(UInt32(data=status["faults"]))
            self._publish_motor_status(enabled=status["state"] != 0,
                                       safe_stop=bool(status["faults"] & 0xFFFF),
                                       fault_bits=status["faults"] & 0xFFFF,
                                       stamp=stamp)

        elif msg_type == MsgType.TLM_SCAN:
            distances = _scan_distances(payload)
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = "laser_link"
            scan.angle_min = 0.0
            scan.angle_max = 2.0 * math.pi
            scan.angle_increment = 2.0 * math.pi / SCAN_SECTORS
            scan.range_min = 0.15
            scan.range_max = 12.0
            scan.ranges = distances
            self.pub_scan.publish(scan)

        elif msg_type == MsgType.TLM_IMU:
            imu = decode_imu(payload)
            msg = Imu()
            msg.header.stamp = stamp
            msg.header.frame_id = self._imu_frame
            msg.orientation = rpy_to_quat(
                imu["roll_deg"], imu["pitch_deg"], imu["yaw_deg"])
            msg.angular_velocity.z = math.radians(imu["gz_dps"])
            msg.angular_velocity_covariance[0] = -1.0  # only z measured here
            self.pub_imu.publish(msg)

        elif msg_type == MsgType.TLM_ENCODERS:
            ticks = decode_encoders(payload)
            arr = Int32MultiArray()
            arr.data = ticks
            self.pub_encoders.publish(arr)

        elif msg_type == MsgType.TLM_POWER:
            power = decode_power(payload)
            battery = BatteryState()
            battery.header.stamp = stamp
            battery.voltage = power["battery_v"]
            battery.current = power["current_a"]
            battery.temperature = power["temperature_c"]
            battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
            self.pub_battery.publish(battery)

        elif msg_type == MsgType.EVT_FAULT:
            code, arg = decode_fault(payload)
            self.get_logger().error("firmware fault 0x%04X (arg %d)", code, arg)
            self.pub_faults.publish(UInt32(data=code))

        elif msg_type == MsgType.EVT_TEXT:
            text = String()
            text.data = payload.decode("ascii", errors="replace")
            self.pub_text.publish(text)

        elif msg_type == MsgType.EVT_HEARTBEAT:
            self.pub_connected.publish(Bool(data=True))

        elif msg_type == MsgType.ACK:
            self.get_logger().debug("firmware ACK")

        elif msg_type == MsgType.NACK:
            self.get_logger().warning("firmware NACK")

    def _publish_motor_status(self, enabled, safe_stop, fault_bits, stamp) -> None:
        """Minimum viable MotorStatus from firmware status telemetry."""
        msg = MotorStatus()
        msg.header.stamp = stamp
        msg.enabled = enabled
        msg.safe_stop = safe_stop
        msg.fault_bits = fault_bits & 0xFFFF
        self.pub_motor_status.publish(msg)

    # ------------------------------------------------------------------ #
    # Command forwarding
    # ------------------------------------------------------------------ #
    def _on_motor_command(self, msg: MotorCommand) -> None:
        if msg.mode == MotorCommand.MODE_BODY_VELOCITY:
            payload = encode_velocity(
                msg.body_velocity[0], msg.body_velocity[1], msg.body_velocity[2])
            self._write_frame(MsgType.CMD_VELOCITY, payload)
        elif msg.mode == MotorCommand.MODE_WHEEL_VELOCITY:
            # The firmware master computes wheel targets from body velocity;
            # wheel-space commands must be converted before reaching the wire.
            vx, vy, wz = wheels_to_body(msg.wheel_velocity)
            self._write_frame(MsgType.CMD_VELOCITY, encode_velocity(vx, vy, wz))
        else:
            self.get_logger().warning(
                "MODE_DIRECT_PWM not supported on the serial link; ignored")
            return

        if msg.enable != self._last_enable_sent:
            self._write_frame(MsgType.CMD_ENABLE, encode_enable(msg.enable))
            self._last_enable_sent = msg.enable

    def _on_set_pid(self, msg: Float32MultiArray) -> None:
        """Set PID gains for one wheel: data = [index, kp, ki, kd]."""
        if len(msg.data) != 4:
            self.get_logger().error("set_pid expects [index, kp, ki, kd]")
            return
        from thunders_hardware.protocol import encode_set_pid  # local import

        index = int(msg.data[0])
        payload = encode_set_pid(index, msg.data[1], msg.data[2], msg.data[3])
        if self._write_frame(MsgType.CMD_SET_PID, payload):
            self.get_logger().info("PID gains sent for wheel %d", index)

    # ------------------------------------------------------------------ #
    # Services
    # ------------------------------------------------------------------ #
    def _on_ping(self, request, response):
        del request
        ok = self._write_frame(MsgType.PING, b"")
        response.success = ok
        response.message = "PING frame sent" if ok else "serial link down"
        return response

    def _on_reset(self, request, response):
        del request
        ok = self._write_frame(MsgType.RESET, b"")
        response.success = ok
        response.message = "RESET frame sent" if ok else "serial link down"
        return response

    # ------------------------------------------------------------------ #
    # Watchdogs
    # ------------------------------------------------------------------ #
    def _reconnect_timer(self) -> None:
        self._open_port()

    def _watchdog(self) -> None:
        silent_for = time.monotonic() - self._last_rx_monotonic
        connected = self._serial is not None and silent_for < self._comm_timeout
        self.pub_connected.publish(Bool(data=connected))

    # ------------------------------------------------------------------ #
    # Mock firmware (for host/CI testing without hardware)
    # ------------------------------------------------------------------ #
    def _mock_loop(self) -> None:
        t0 = time.monotonic()
        while not self._stop_requested and rclpy.ok():
            time.sleep(0.05)
            t = time.monotonic() - t0
            self._handle_frame(MsgType.TLM_ODOM, struct.pack(
                "<iihhhH",
                int(0.1 * math.sin(t) * 1000), int(0.1 * math.cos(t) * 1000),
                int((t * 10.0) % 36000), int(50), int(5), int(t * 20) & 0xFFFF))
            self._handle_frame(MsgType.TLM_STATUS, struct.pack(
                "<hhBIH", 11100, 900, 1, 0, int(t * 20) & 0xFFFF))
            self._handle_frame(MsgType.TLM_IMU, struct.pack(
                "<hhhhhh", 0, int(2 * math.sin(t)), int(t * 10) % 36000,
                0, 0, int(10 * math.sin(t * 0.5))))
            self._handle_frame(MsgType.EVT_HEARTBEAT, struct.pack("<H", 0x00))

    def destroy_node(self) -> bool:
        self._stop_requested = True
        self._close_port()
        return super().destroy_node()


# ---------------------------------------------------------------------- #
# Math helpers
# ---------------------------------------------------------------------- #
def rpy_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float):
    """ZYX (aerospace) Euler angles in degrees -> geometry_msgs Quaternion."""
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    cr, cp, cy = math.cos(roll / 2), math.cos(pitch / 2), math.cos(yaw / 2)
    sr, sp, sy = math.sin(roll / 2), math.sin(pitch / 2), math.sin(yaw / 2)
    quat = Imu().orientation.__class__()
    quat.x = sr * cp * cy - cr * sp * sy
    quat.y = cr * sp * cy + sr * cp * sy
    quat.z = cr * cp * sy - sr * sp * cy
    quat.w = cr * cp * cy + sr * sp * sy
    return quat


def _scan_distances(payload: bytes) -> list:
    """TLM_SCAN payload -> LaserScan ranges (inf when a sector is invalid)."""
    sectors = struct.unpack("<16B", payload)
    return [float("inf") if cm >= 255 else cm / 100.0 for cm in sectors]


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
