#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# IMU node: consumes the raw firmware IMU telemetry (MPU6050 via
# thunders_hardware/serial_bridge) and publishes a covariance-annotated
# sensor_msgs/Imu on /imu/data. Provides gyro-bias calibration through
# /imu/calibrate (the robot must stay perfectly still during it).

"""IMU refinement node for the Thunders MPU6050."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

QOS_SENSOR = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class ImuNode(Node):
    """Publishes /imu/data with gyro bias correction and covariances."""

    def __init__(self) -> None:
        super().__init__("imu_node")

        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("gyro_bias_samples", 200)
        self.declare_parameter("orientation_var", 1e-3)
        self.declare_parameter("gyro_var", 1e-4)

        self._frame = str(self.get_parameter("frame_id").value)
        self._bias_samples = int(self.get_parameter("gyro_bias_samples").value)
        self._orientation_var = float(self.get_parameter("orientation_var").value)
        self._gyro_var = float(self.get_parameter("gyro_var").value)

        self._gyro_bias_z = 0.0
        self._calibration_samples: list[float] = []
        self._calibrating = False

        self.sub_raw = self.create_subscription(
            Imu, "hardware/imu_raw", self._on_raw, QOS_SENSOR)
        self.pub_imu = self.create_publisher(Imu, "imu/data", QOS_SENSOR)
        self.srv_calibrate = self.create_service(
            Trigger, "imu/calibrate", self._on_calibrate)

        self.get_logger().info(
            "imu_node: frame=%s, gyro bias calibration uses %d samples",
            self._frame, self._bias_samples)

    def _on_raw(self, msg: Imu) -> None:
        if self._calibrating:
            self._calibration_samples.append(msg.angular_velocity.z)
            if len(self._calibration_samples) >= self._bias_samples:
                n = len(self._calibration_samples)
                self._gyro_bias_z = sum(self._calibration_samples) / n
                self._calibrating = False
                self._calibration_samples.clear()
                self.get_logger().info(
                    "gyro bias calibration done: %.5f rad/s over %d samples",
                    self._gyro_bias_z, n)
            return

        out = Imu()
        out.header = msg.header
        out.header.frame_id = self._frame
        out.orientation = msg.orientation
        out.orientation_covariance[8] = self._orientation_var
        out.angular_velocity = msg.angular_velocity
        out.angular_velocity.z -= self._gyro_bias_z
        out.angular_velocity_covariance[8] = self._gyro_var
        # Linear acceleration is not carried by the firmware TLM_IMU packet.
        out.linear_acceleration_covariance[0] = -1.0
        self.pub_imu.publish(out)

    def _on_calibrate(self, request, response):
        del request
        if self._calibrating:
            response.success = False
            response.message = "calibration already running"
        else:
            self._calibrating = True
            self._calibration_samples.clear()
            response.success = True
            response.message = (
                f"gyro bias calibration started ({self._bias_samples} samples, "
                "keep the robot still)")
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
