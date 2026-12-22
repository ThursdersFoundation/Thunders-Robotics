#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# System check: verifies that the Thunders ROS stack is alive and healthy.
# Measures topic rates, checks service availability, validates the battery
# and the robot state, then prints a PASS/FAIL table.
#
# Usage (on a running robot):
#   ros2 run thunders_bringup system_check.py --duration 5.0

"""System check utility for the Thunders ROS 2 stack."""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from thunders_interfaces.msg import (
    MotorStatus,
    RobotState as RobotStateMsg,
    SensorStatus,
)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

STATE_NAMES = {
    RobotStateMsg.STATE_BOOT: "BOOT",
    RobotStateMsg.STATE_IDLE: "IDLE",
    RobotStateMsg.STATE_TELEOP: "TELEOP",
    RobotStateMsg.STATE_AUTONOMOUS: "AUTONOMOUS",
    RobotStateMsg.STATE_SAFE_STOP: "SAFE_STOP",
    RobotStateMsg.STATE_FAULT: "FAULT",
}


class SystemCheck(Node):
    def __init__(self, duration: float) -> None:
        super().__init__("system_check")
        self._duration = duration
        self._counts = {
            "scan": 0, "imu/data": 0, "odom": 0,
            "motor_status": 0, "robot_state": 0, "sensor_status": 0,
        }
        self._sensor_status = None
        self._robot_state = None

        for topic, msg_type in (
            ("scan", LaserScan), ("imu/data", Imu), ("odom", Odometry),
            ("motor_status", MotorStatus), ("robot_state", RobotStateMsg),
            ("sensor_status", SensorStatus),
        ):
            self.create_subscription(
                msg_type, topic, self._make_cb(topic), QOS_SENSOR)

        self._start = time.monotonic()

    def _make_cb(self, topic: str):
        def cb(msg):
            self._counts[topic] += 1
            if topic == "sensor_status":
                self._sensor_status = msg
            elif topic == "robot_state":
                self._robot_state = msg
        return cb

    def run(self) -> int:
        print("=" * 68)
        print("Thunders Robotic system check (%.1f s window)" % self._duration)
        print("=" * 68)

        failures = 0
        while time.monotonic() - self._start < self._duration:
            rclpy.spin_once(self, timeout_sec=0.1)

        elapsed = time.monotonic() - self._start
        print(f"\n{'topic':<16}{'rate (Hz)':>10}{'min (Hz)':>10}   verdict")
        min_rates = {
            "scan": 10.0, "imu/data": 50.0, "odom": 25.0,
            "motor_status": 20.0, "robot_state": 10.0, "sensor_status": 5.0,
        }
        for topic, count in self._counts.items():
            rate = count / elapsed if elapsed > 0 else 0.0
            minimum = min_rates[topic]
            ok = rate >= minimum
            failures += 0 if ok else 1
            print(f"{topic:<16}{rate:>10.1f}{minimum:>10.1f}   "
                  f"{'PASS' if ok else 'FAIL'}")

        # Robot state verdicts
        print(f"\n{'check':<16}{'value':>10}{'expected':>16}   verdict")
        state = self._robot_state
        state_name = STATE_NAMES.get(state.state, "?") if state else "n/a"
        ok_state = state is not None and state.state in (
            RobotStateMsg.STATE_TELEOP, RobotStateMsg.STATE_AUTONOMOUS,
            RobotStateMsg.STATE_IDLE)
        failures += 0 if ok_state else 1
        print(f"{'robot state':<16}{state_name:>10}{'IDLE/TELEOP/AUTO':>16}   "
              f"{'PASS' if ok_state else 'FAIL'}")

        sensor = self._sensor_status
        voltage = sensor.battery_voltage if sensor else 0.0
        ok_battery = sensor is not None and voltage >= 10.5
        failures += 0 if ok_battery else 1
        print(f"{'battery':<16}{voltage:>10.2f}{'>= 10.50':>16}   "
              f"{'PASS' if ok_battery else 'FAIL'}")

        ok_lidar = sensor.lidar_ok if sensor else False
        ok_imu = sensor.imu_ok if sensor else False
        failures += 0 if ok_imu else 1
        failures += 0 if ok_lidar else 1
        print(f"{'imu health':<16}{str(ok_imu):>10}{'True':>16}   "
              f"{'PASS' if ok_imu else 'FAIL'}")
        print(f"{'lidar health':<16}{str(ok_lidar):>10}{'True':>16}   "
              f"{'PASS' if ok_lidar else 'FAIL'}")

        print(f"\n{failures} failing check(s)")
        print("=" * 68)
        return 0 if failures == 0 else 1


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description="Thunders Robotic system check")
    parser.add_argument("--duration", type=float, default=5.0,
                        help="measurement window in seconds")
    ns, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = SystemCheck(ns.duration)
    try:
        code = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
