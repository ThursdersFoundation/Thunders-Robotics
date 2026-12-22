#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Lidar node: converts the 16-sector distance summary from the firmware
# (RPLidar A1M8 harvested by the STM32, TLM_SCAN packets) into a proper
# sensor_msgs/LaserScan on /scan. Ranges outside the sensor envelope become
# +inf so Nav2 costmaps treat them as "unknown, assume free" correctly.

"""Lidar scan node for the Thunders RPLidar A1M8."""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class LidarNode(Node):
    """Publishes /scan from the 16-sector firmware telemetry."""

    def __init__(self) -> None:
        super().__init__("lidar_node")

        self.declare_parameter("frame_id", "laser_link")
        self.declare_parameter("sector_count", 16)
        self.declare_parameter("range_min", 0.15)   # RPLidar A1M8 minimum
        self.declare_parameter("range_max", 12.0)   # RPLidar A1M8 maximum
        self.declare_parameter("angular_offset_deg", 0.0)

        self._frame = str(self.get_parameter("frame_id").value)
        self._sectors = int(self.get_parameter("sector_count").value)
        self._range_min = float(self.get_parameter("range_min").value)
        self._range_max = float(self.get_parameter("range_max").value)
        self._angle_offset = math.radians(
            float(self.get_parameter("angular_offset_deg").value))

        self.sub_scan = self.create_subscription(
            LaserScan, "hardware/scan_sectors", self._on_sector_scan, QOS_SENSOR)
        self.pub_scan = self.create_publisher(LaserScan, "scan", QOS_SENSOR)

        self.get_logger().info(
            "lidar_node: %d sectors, %.2f-%.2f m",
            self._sectors, self._range_min, self._range_max)

    def _on_sector_scan(self, msg: LaserScan) -> None:
        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = self._frame
        scan.angle_min = self._angle_offset
        scan.angle_max = self._angle_offset + 2.0 * math.pi
        scan.angle_increment = 2.0 * math.pi / self._sectors
        scan.time_increment = 0.0
        scan.scan_time = 0.0
        scan.range_min = self._range_min
        scan.range_max = self._range_max
        scan.ranges = list(msg.ranges)
        # Clamp everything into the sensor envelope (inf stays inf).
        scan.ranges = [
            r if (math.isinf(r) or self._range_min <= r <= self._range_max)
            else (self._range_min if r < self._range_min else float("inf"))
            for r in scan.ranges
        ]
        self.pub_scan.publish(scan)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
