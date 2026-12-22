#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Camera node: USB camera (V4L2) via OpenCV, published as sensor_msgs/Image
# + CameraInfo. cv_bridge is not used - the numpy frame is packed into the
# message directly so the node only needs python3-opencv.

"""USB camera node for the Thunders platform."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

try:
    import cv2
    import numpy as np
    HAVE_CV2 = True
except ImportError:
    HAVE_CV2 = False

QOS_SENSOR = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)


class CameraNode(Node):
    """Captures frames and publishes /image_raw + /camera_info."""

    def __init__(self) -> None:
        super().__init__("camera_node")

        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("frame_id", "camera_link")
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fx", 554.38)   # default pinhole for 640x480, 60 deg hfov
        self.declare_parameter("fy", 554.38)
        self.declare_parameter("cx", 320.5)
        self.declare_parameter("cy", 240.5)

        self._device = str(self.get_parameter("device").value)
        self._frame = str(self.get_parameter("frame_id").value)
        fps = float(self.get_parameter("fps").value)
        self._width = int(self.get_parameter("width").value)
        self._height = int(self.get_parameter("height").value)
        self._fx = float(self.get_parameter("fx").value)
        self._fy = float(self.get_parameter("fy").value)
        self._cx = float(self.get_parameter("cx").value)
        self._cy = float(self.get_parameter("cy").value)

        self.pub_image = self.create_publisher(Image, "image_raw", QOS_SENSOR)
        self.pub_info = self.create_publisher(CameraInfo, "camera_info", QOS_SENSOR)

        self._capture = None
        if HAVE_CV2:
            self._capture = cv2.VideoCapture(self._device)
            self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
            self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
            self._capture.set(cv2.CAP_PROP_FPS, fps)
            if not self._capture.isOpened():
                self.get_logger().error(
                    "cannot open camera %s; will keep retrying", self._device)
        else:
            self.get_logger().error(
                "OpenCV is not installed; install python3-opencv to use the camera")

        self._timer = self.create_timer(1.0 / fps, self._capture_loop)
        self.get_logger().info("camera_node: %s @ %.1f fps", self._device, fps)

    def _capture_loop(self) -> None:
        if not HAVE_CV2 or self._capture is None:
            return
        ok, frame = self._capture.read()
        if not ok:
            return  # transient read failure: skip this frame

        stamp = self.get_clock().now().to_msg()

        image = Image()
        image.header.stamp = stamp
        image.header.frame_id = self._frame
        image.height = frame.shape[0]
        image.width = frame.shape[1]
        image.encoding = "bgr8"
        image.is_bigendian = 0
        image.step = int(frame.shape[1]) * 3
        image.data = frame.tobytes()
        self.pub_image.publish(image)

        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self._frame
        info.width = int(frame.shape[1])
        info.height = int(frame.shape[0])
        info.k = [self._fx, 0.0, self._cx,
                  0.0, self._fy, self._cy,
                  0.0, 0.0, 1.0]
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.pub_info.publish(info)

    def destroy_node(self) -> bool:
        if self._capture is not None:
            self._capture.release()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
