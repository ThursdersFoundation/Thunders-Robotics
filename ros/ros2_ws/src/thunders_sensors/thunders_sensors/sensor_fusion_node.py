#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Sensor fusion node: fuses wheel odometry (prediction) with the IMU heading
# (yaw update) through the lightweight 2D EKF in ekf_core.py. Output is
# /odom_fused. For production navigation prefer robot_localization with
# thunders_bringup/config/ekf.yaml; this node is the dependency-free fallback.

"""Sensor fusion node (wheel odometry + IMU -> /odom_fused)."""

from __future__ import annotations

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from thunders_sensors.ekf_core import Pose2DEKF

QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


def yaw_to_quat_components(yaw: float) -> tuple:
    """Yaw angle -> (x, y, z, w) quaternion components (pure, for tests)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class SensorFusionNode(Node):
    """Publishes /odom_fused: wheel odom prediction + IMU yaw updates."""

    def __init__(self) -> None:
        super().__init__("sensor_fusion_node")

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("imu_yaw_var", 5e-4)

        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._imu_yaw_var = float(self.get_parameter("imu_yaw_var").value)

        self._ekf = Pose2DEKF()
        self._last_stamp = None
        self._last_twist = (0.0, 0.0, 0.0)
        self._have_imu = False
        self._imu_yaw = 0.0

        self.sub_odom = self.create_subscription(
            Odometry, "odom", self._on_odom, QOS_SENSOR)
        self.sub_imu = self.create_subscription(
            Imu, "imu/data", self._on_imu, QOS_SENSOR)
        self.pub_odom = self.create_publisher(Odometry, "odom_fused", QOS_SENSOR)

        self.get_logger().info(
            "sensor_fusion_node: wheel odom prediction + IMU yaw update")

    def _on_odom(self, msg: Odometry) -> None:
        stamp = msg.header.stamp

        # Predict with the latest twist since the previous odom message.
        if self._last_stamp is not None:
            dt = (rclpy.time.Time.from_msg(stamp)
                  - rclpy.time.Time.from_msg(self._last_stamp)).nanoseconds * 1e-9
            if 0.0 < dt < 0.5:
                vx, vy, wz = self._last_twist
                self._ekf.predict(vx, vy, wz, dt)
                if self._have_imu:
                    self._ekf.update_yaw(self._imu_yaw, self._imu_yaw_var)
        self._last_stamp = stamp

        self._last_twist = (
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.angular.z,
        )

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self._odom_frame
        out.child_frame_id = self._base_frame
        out.pose.pose.position.x = self._ekf.x
        out.pose.pose.position.y = self._ekf.y
        _, _, qz, qw = yaw_to_quat_components(self._ekf.yaw)
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.pose.covariance[0] = self._ekf.pos_var
        out.pose.covariance[7] = self._ekf.pos_var
        out.pose.covariance[35] = self._ekf.yaw_var
        out.twist.twist.linear.x = self._last_twist[0]
        out.twist.twist.linear.y = self._last_twist[1]
        out.twist.twist.angular.z = self._last_twist[2]
        self.pub_odom.publish(out)

    def _on_imu(self, msg: Imu) -> None:
        qz = msg.orientation.z
        qw = msg.orientation.w
        self._imu_yaw = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)
        self._have_imu = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
