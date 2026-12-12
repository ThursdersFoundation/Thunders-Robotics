#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Top level robot node: owns the state machine, gates /cmd_vel through the
# safety rules and mirrors the firmware state to the ROS world.

"""Robot orchestration node for the Thunders omni-drive platform."""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from thunders_interfaces.msg import (
    MotorCommand,
    MotorStatus,
    RobotState as RobotStateMsg,
    SensorStatus,
)

from thunders_robot.robot_state import RobotState, RobotStatus, fault_bits_to_flags

QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
QOS_CONTROL = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


class RobotNode(Node):
    """Owns the robot state machine and the /cmd_vel safety gate."""

    def __init__(self) -> None:
        super().__init__("robot_node")

        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("cmd_timeout_sec", 0.5)
        self.declare_parameter("max_linear_velocity", 0.8)
        self.declare_parameter("max_angular_velocity", 1.5)
        self.declare_parameter("battery_nominal_voltage", 11.1)
        self.declare_parameter("battery_warn_voltage", 10.5)
        self.declare_parameter("battery_critical_voltage", 9.9)

        self._rate_hz = float(self.get_parameter("rate_hz").value)
        self._cmd_timeout = float(self.get_parameter("cmd_timeout_sec").value)
        self._max_lin = float(self.get_parameter("max_linear_velocity").value)
        self._max_ang = float(self.get_parameter("max_angular_velocity").value)
        self._v_warn = float(self.get_parameter("battery_warn_voltage").value)
        self._v_crit = float(self.get_parameter("battery_critical_voltage").value)

        self._robot = RobotState()
        self._last_cmd_time = self.get_clock().now()
        self._last_cmd = Twist()
        self._battery_voltage = 0.0
        self._sequence = 0

        # --- ROS plumbing -------------------------------------------------
        self.sub_motor_status = self.create_subscription(
            MotorStatus, "motor_status", self._on_motor_status, QOS_SENSOR)
        self.sub_sensor_status = self.create_subscription(
            SensorStatus, "sensor_status", self._on_sensor_status, QOS_SENSOR)
        self.sub_cmd_vel = self.create_subscription(
            Twist, "cmd_vel", self._on_cmd_vel, QOS_CONTROL)

        self.pub_robot_state = self.create_publisher(
            RobotStateMsg, "robot_state", QOS_CONTROL)
        self.pub_motor_command = self.create_publisher(
            MotorCommand, "motor_command", QOS_CONTROL)

        self.srv_enable = self.create_service(
            Trigger, "robot/enable", self._on_enable)
        self.srv_disable = self.create_service(
            Trigger, "robot/disable", self._on_disable)
        self.srv_estop = self.create_service(
            Trigger, "robot/estop", self._on_estop)

        self._timer = self.create_timer(1.0 / self._rate_hz, self._tick)
        self.get_logger().info("robot_node started (state=BOOT)")

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #
    def _on_motor_status(self, msg: MotorStatus) -> None:
        if msg.fault_bits:
            self._robot.report_faults(msg.fault_bits)
            self.get_logger().warning(
                "firmware faults: %s", ", ".join(fault_bits_to_flags(msg.fault_bits)))

    def _on_sensor_status(self, msg: SensorStatus) -> None:
        self._battery_voltage = float(msg.battery_voltage)
        if msg.fault_bits:
            self._robot.report_faults(msg.fault_bits)
        if self._battery_voltage > 0.1 and self._battery_voltage < self._v_crit:
            self._robot.report_faults(0x0002)  # SafetyFlags.BATTERY_CRITICAL

    def _on_cmd_vel(self, msg: Twist) -> None:
        if not self._robot.velocity_allowed():
            return
        self._last_cmd_time = self.get_clock().now()
        self._last_cmd = self._clamp_twist(msg)

    def _clamp_twist(self, msg: Twist) -> Twist:
        out = Twist()
        out.linear.x = _clamp(msg.linear.x, self._max_lin)
        out.linear.y = _clamp(msg.linear.y, self._max_lin)
        out.angular.z = _clamp(msg.angular.z, self._max_ang)
        return out

    # ------------------------------------------------------------------ #
    # Services
    # ------------------------------------------------------------------ #
    def _on_enable(self, request, response):
        del request
        if self._robot.clear_faults():
            self._robot.transition(RobotStatus.TELEOP)
            response.success = True
            response.message = "motors enabled, state=TELEOP"
        else:
            response.success = False
            response.message = "hard faults latched: " + ", ".join(
                fault_bits_to_flags(self._robot.fault_bits))
        return response

    def _on_disable(self, request, response):
        del request
        ok = self._robot.transition(RobotStatus.IDLE)
        response.success = ok
        response.message = "state=IDLE" if ok else "transition not allowed"
        return response

    def _on_estop(self, request, response):
        del request
        self._robot.press_estop()
        self._publish_command(enable=False)
        response.success = True
        response.message = "emergency stop latched"
        return response

    # ------------------------------------------------------------------ #
    # Periodic work
    # ------------------------------------------------------------------ #
    def _tick(self) -> None:
        # Command watchdog: stop driving when /cmd_vel goes silent.
        idle_for = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        if idle_for > self._cmd_timeout:
            self._last_cmd = Twist()

        if not self._robot.velocity_allowed():
            self._publish_command(enable=False)
        else:
            self._publish_command(enable=True)

        self._publish_robot_state()

    def _publish_command(self, enable: bool) -> None:
        cmd = MotorCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.mode = MotorCommand.MODE_BODY_VELOCITY
        cmd.body_velocity = [
            self._last_cmd.linear.x,
            self._last_cmd.linear.y,
            self._last_cmd.angular.z,
        ]
        cmd.enable = enable
        self.pub_motor_command.publish(cmd)

    def _publish_robot_state(self) -> None:
        msg = RobotStateMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = int(self._robot.state)
        msg.safety_flags = self._robot.fault_bits & 0xFFFF
        msg.estop = self._robot.estop
        msg.battery_voltage = self._battery_voltage
        self._sequence += 1
        msg.sequence = self._sequence
        self.pub_robot_state.publish(msg)

    def enter_teleop(self) -> None:
        """Called by robot_manager once hardware is verified."""
        if self._robot.state == RobotStatus.BOOT:
            self._robot.transition(RobotStatus.IDLE)


def _clamp(value: float, limit: float) -> float:
    if not math.isfinite(value):
        return 0.0
    return max(-limit, min(limit, value))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
