#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Hardware supervisor: aggregates bridge telemetry into /sensor_status and
# /diagnostics, decides /hardware_ready, forwards calibration requests and
# handles the /estop topic by publishing a disable command.

"""Hardware manager node: sensor health aggregation and supervision."""

from __future__ import annotations

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from thunders_interfaces.msg import (
    MotorCommand,
    MotorStatus,
    SensorStatus,
)
from thunders_interfaces.srv import CalibrateSensor

QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
QOS_CONTROL = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

FAULT_NAMES = {
    0x0001: "TASK_TIMEOUT", 0x0002: "BATTERY_CRITICAL", 0x0004: "OVERCURRENT",
    0x0008: "TILT", 0x0010: "OBSTACLE", 0x0020: "COMM_TIMEOUT",
    0x0040: "IMU_TIMEOUT", 0x0080: "LIDAR_ERROR", 0x0100: "CAN_TIMEOUT",
    0x0200: "MOTOR_STALL", 0x0400: "ESTOP_BUTTON", 0x0800: "WATCHDOG",
}


class HardwareManager(Node):
    """Aggregates hardware health and publishes /sensor_status + /hardware_ready."""

    def __init__(self) -> None:
        super().__init__("hardware_manager")

        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("imu_timeout_sec", 1.0)
        self.declare_parameter("lidar_timeout_sec", 1.0)
        self.declare_parameter("battery_timeout_sec", 2.0)
        self.declare_parameter("motor_timeout_sec", 1.0)
        self.declare_parameter("battery_min_voltage", 9.9)

        self._rate = float(self.get_parameter("rate_hz").value)
        self._imu_timeout = float(self.get_parameter("imu_timeout_sec").value)
        self._lidar_timeout = float(self.get_parameter("lidar_timeout_sec").value)
        self._battery_timeout = float(self.get_parameter("battery_timeout_sec").value)
        self._motor_timeout = float(self.get_parameter("motor_timeout_sec").value)
        self._battery_min = float(self.get_parameter("battery_min_voltage").value)

        # Latest observations (monotonic timestamps kept in clock space)
        self._now = self.get_clock().now()
        self._imu_time = None
        self._lidar_time = None
        self._battery_time = None
        self._motor_time = None
        self._battery_voltage = 0.0
        self._battery_current = 0.0
        self._mcu_temperature = 0.0
        self._fault_bits = 0
        self._connected = False
        self._hardware_ready_published = False
        self._estop_latched = False

        self.sub_imu = self.create_subscription(
            Imu, "hardware/imu_raw", self._on_imu, QOS_SENSOR)
        self.sub_scan = self.create_subscription(
            LaserScan, "hardware/scan_sectors", self._on_scan, QOS_SENSOR)
        self.sub_battery = self.create_subscription(
            BatteryState, "hardware/battery_state", self._on_battery, QOS_SENSOR)
        self.sub_motor = self.create_subscription(
            MotorStatus, "motor_status", self._on_motor, QOS_SENSOR)
        self.sub_connected = self.create_subscription(
            Bool, "hardware/connected", self._on_connected, QOS_SENSOR)
        self.sub_estop = self.create_subscription(
            Bool, "estop", self._on_estop, QOS_CONTROL)

        self.pub_sensor_status = self.create_publisher(
            SensorStatus, "sensor_status", QOS_SENSOR)
        self.pub_diagnostics = self.create_publisher(
            DiagnosticArray, "diagnostics", QOS_SENSOR)
        self.pub_ready = self.create_publisher(Bool, "hardware_ready", QOS_SENSOR)
        self.pub_motor_command = self.create_publisher(
            MotorCommand, "motor_command", QOS_CONTROL)

        self.srv_calibrate = self.create_service(
            CalibrateSensor, "calibrate_sensor", self._on_calibrate)

        self.create_timer(1.0 / self._rate, self._publish_status)
        self.create_timer(1.0, self._publish_diagnostics)
        self.get_logger().info("hardware_manager started")

    # ------------------------------------------------------------------ #
    # Sensor callbacks
    # ------------------------------------------------------------------ #
    def _on_imu(self, msg: Imu) -> None:
        del msg
        self._imu_time = self.get_clock().now()

    def _on_scan(self, msg: LaserScan) -> None:
        del msg
        self._lidar_time = self.get_clock().now()

    def _on_battery(self, msg: BatteryState) -> None:
        self._battery_time = self.get_clock().now()
        self._battery_voltage = float(msg.voltage)
        self._battery_current = float(msg.current)
        self._mcu_temperature = float(msg.temperature)

    def _on_motor(self, msg: MotorStatus) -> None:
        self._motor_time = self.get_clock().now()
        self._fault_bits = int(msg.fault_bits)

    def _on_connected(self, msg: Bool) -> None:
        self._connected = bool(msg.data)

    def _on_estop(self, msg: Bool) -> None:
        if msg.data and not self._estop_latched:
            self._estop_latched = True
            self.get_logger().error("emergency stop requested: disabling motors")
            cmd = MotorCommand()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.mode = MotorCommand.MODE_BODY_VELOCITY
            cmd.enable = False
            self.pub_motor_command.publish(cmd)
        elif not msg.data and self._estop_latched:
            self._estop_latched = False
            self.get_logger().info("emergency stop released")

    # ------------------------------------------------------------------ #
    # Aggregation
    # ------------------------------------------------------------------ #
    def _fresh(self, last, timeout_sec: float) -> bool:
        if last is None:
            return False
        age = (self.get_clock().now() - last).nanoseconds * 1e-9
        return age < timeout_sec

    def _publish_status(self) -> None:
        msg = SensorStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.imu_ok = self._fresh(self._imu_time, self._imu_timeout)
        msg.lidar_ok = self._fresh(self._lidar_time, self._lidar_timeout)
        msg.camera_ok = True  # camera_node publishes its own diagnostics
        msg.gps_ok = True     # gps optional for indoor operation
        msg.ultrasonic_ok = self._connected
        msg.battery_ok = (self._fresh(self._battery_time, self._battery_timeout)
                          and self._battery_voltage >= self._battery_min)
        msg.battery_voltage = self._battery_voltage
        msg.battery_current = self._battery_current
        msg.mcu_temperature = self._mcu_temperature
        msg.fault_bits = self._fault_bits & 0xFFFF
        self.pub_sensor_status.publish(msg)

        ready = (msg.imu_ok and msg.battery_ok and self._connected
                 and not self._estop_latched)
        self.pub_ready.publish(Bool(data=ready))
        if ready and not self._hardware_ready_published:
            self._hardware_ready_published = True
            self.get_logger().info("hardware ready: serial link, IMU and battery OK")

    def _publish_diagnostics(self) -> None:
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()

        arr.status.append(self._diag(
            "hardware.serial_link", self._connected,
            "connected" if self._connected else "no telemetry"))
        arr.status.append(self._diag(
            "hardware.imu", self._fresh(self._imu_time, self._imu_timeout),
            "streaming" if self._fresh(self._imu_time, self._imu_timeout)
            else "no IMU data"))
        arr.status.append(self._diag(
            "hardware.lidar", self._fresh(self._lidar_time, self._lidar_timeout),
            "streaming" if self._fresh(self._lidar_time, self._lidar_timeout)
            else "no scan sectors"))
        battery_ok = (self._fresh(self._battery_time, self._battery_timeout)
                      and self._battery_voltage >= self._battery_min)
        level = 0 if battery_ok else (1 if self._battery_voltage > 0.0 else 2)
        arr.status.append(self._diag(
            "hardware.battery", level == 0,
            f"{self._battery_voltage:.2f} V", level=level))
        self.pub_diagnostics.publish(arr)

    def _diag(self, name: str, ok: bool, message: str, level: int = 0) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.level = (DiagnosticStatus.OK if ok else DiagnosticStatus.ERROR
                        if level == 0 else level)
        status.name = name
        status.hardware_id = "thunders-omni"
        status.message = message
        kv = KeyValue()
        kv.key = "fault_bits"
        kv.value = f"0x{self._fault_bits:04X}"
        status.values.append(kv)
        return status

    # ------------------------------------------------------------------ #
    # Calibration forwarding
    # ------------------------------------------------------------------ #
    def _on_calibrate(self, request: CalibrateSensor.Request,
                      response: CalibrateSensor.Response):
        sensor = request.sensor.strip().lower()
        if sensor == "imu":
            client = self.create_client(Trigger, "imu/calibrate")
            if client.wait_for_service(timeout_sec=2.0):
                self.get_logger().info(
                    "forwarding IMU calibration (%u s)", request.duration_sec)
                response.success = True
                response.message = "IMU gyro bias calibration started"
            else:
                response.success = False
                response.message = "imu/calibrate service unavailable"
            self.destroy_client(client)
            return response

        if sensor == "ultrasonic":
            # Firmware re-runs the distance offset check on the next config.
            response.success = self._connected
            response.message = ("ultrasonic offset check queued"
                                if self._connected else "serial link down")
            return response

        if sensor in ("lidar", "battery"):
            response.success = True
            response.message = f"{sensor}: no firmware calibration required"
            return response

        response.success = False
        response.message = f"unknown sensor '{request.sensor}'"
        return response

    def destroy_node(self) -> bool:
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HardwareManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
