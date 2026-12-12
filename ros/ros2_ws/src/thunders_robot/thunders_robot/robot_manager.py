#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Robot manager: sequences startup, watches /robot_state and /sensor_status,
# drives automatic recovery and publishes a manager heartbeat used by
# thunders_bringup/scripts/system_check.py.

"""Robot manager node: startup sequencing and supervised recovery."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from thunders_interfaces.msg import RobotState as RobotStateMsg, SensorStatus

from thunders_robot.robot_state import RobotStatus, fault_bits_to_flags

QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class RobotManager(Node):
    """Startup sequencing + supervised recovery for the Thunders robot."""

    def __init__(self) -> None:
        super().__init__("robot_manager")

        self.declare_parameter("startup_timeout_sec", 10.0)
        self.declare_parameter("recovery_attempts", 3)
        self.declare_parameter("heartbeat_rate_hz", 1.0)

        self._startup_timeout = float(
            self.get_parameter("startup_timeout_sec").value)
        self._max_recovery = int(self.get_parameter("recovery_attempts").value)
        rate = float(self.get_parameter("heartbeat_rate_hz").value)

        self._recovery_count = 0
        self._started_at = self.get_clock().now()
        self._hardware_ready = False
        self._current_state = int(RobotStateMsg.STATE_BOOT)
        self._recovering = False

        self.sub_robot_state = self.create_subscription(
            RobotStateMsg, "robot_state", self._on_robot_state, QOS_SENSOR)
        self.sub_sensor_status = self.create_subscription(
            SensorStatus, "sensor_status", self._on_sensor_status, QOS_SENSOR)
        self.sub_hw_ready = self.create_subscription(
            Bool, "hardware_ready", self._on_hardware_ready, QOS_SENSOR)

        self.pub_heartbeat = self.create_publisher(String, "manager_heartbeat", 10)

        self.srv_recover = self.create_service(
            Trigger, "robot/recover", self._on_recover)

        self._hb_timer = self.create_timer(1.0 / rate, self._heartbeat)
        self._watch_timer = self.create_timer(1.0, self._watch)
        self.get_logger().info("robot_manager started")

    # ------------------------------------------------------------------ #
    def _on_hardware_ready(self, msg: Bool) -> None:
        self._hardware_ready = bool(msg.data)

    def _on_robot_state(self, msg: RobotStateMsg) -> None:
        self._current_state = int(msg.state)

    def _on_sensor_status(self, msg: SensorStatus) -> None:
        if msg.fault_bits and not self._recovering:
            self.get_logger().warning(
                "sensor faults detected: %s",
                ", ".join(fault_bits_to_flags(msg.fault_bits)))

    # ------------------------------------------------------------------ #
    def _watch(self) -> None:
        """Startup sequencing + automatic recovery watchdog."""
        now = self.get_clock().now()
        elapsed = (now - self._started_at).nanoseconds * 1e-9

        if self._current_state == int(RobotStateMsg.STATE_BOOT):
            if self._hardware_ready:
                self.get_logger().info("hardware ready, moving to IDLE")
                self._current_state = int(RobotStateMsg.STATE_IDLE)
            elif elapsed > self._startup_timeout:
                self.get_logger().error(
                    "startup timeout after %.1fs without hardware_ready",
                    self._startup_timeout)
            return

        if (self._current_state == int(RobotStateMsg.STATE_SAFE_STOP)
                and not self._recovering
                and self._recovery_count < self._max_recovery):
            self._recovering = True
            self._recovery_count += 1
            self.get_logger().info(
                "auto recovery attempt %d/%d",
                self._recovery_count, self._max_recovery)
            # Give the firmware 2 s to drop its fault bits, then re-enable.
            self._recovery_timer = self.create_timer(2.0, self._on_recovery_timer)

    def _on_recovery_timer(self) -> None:
        timer = getattr(self, "_recovery_timer", None)
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
            self._recovery_timer = None
        self._finish_recovery()

    def _finish_recovery(self) -> None:
        self._recovering = False
        self.call_enable()

    def call_enable(self) -> None:
        """Call /robot/enable asynchronously."""
        client = self.create_client(Trigger, "robot/enable")
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning("robot/enable service unavailable")
            self.destroy_client(client)
            return

        future = client.call_async(Trigger.Request())
        future.add_done_callback(self._enable_done)
        self._enable_client = client  # keep alive until the response arrives

    def _enable_done(self, future) -> None:
        response = future.result()
        if response is not None and response.success:
            self.get_logger().info("recovery successful: %s", response.message)
        else:
            self.get_logger().warning(
                "recovery rejected: %s",
                response.message if response else "no response")

    def _heartbeat(self) -> None:
        msg = String()
        msg.data = (
            f"state={self._current_state} hw_ready={self._hardware_ready} "
            f"recoveries={self._recovery_count}/{self._max_recovery}"
        )
        self.pub_heartbeat.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
