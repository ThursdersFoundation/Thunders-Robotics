"""Wheel odometry: exact-arc differential drive and omni integration."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle


class DiffDriveOdometry:
    """Pose (x, y, theta) integration from wheel speeds (exact arc model)."""

    def __init__(self, wheel_base, initial_pose=(0.0, 0.0, 0.0)):
        if wheel_base <= 0:
            raise ValueError("wheel_base must be positive")
        self.wheel_base = float(wheel_base)
        self.pose = np.asarray(initial_pose, dtype=float).copy()

    def update(self, v_left, v_right, dt):
        """Advance by one dt given wheel linear speeds; returns the pose."""
        v = 0.5 * (float(v_left) + float(v_right))
        omega = (float(v_right) - float(v_left)) / self.wheel_base
        x, y, theta = self.pose
        if abs(omega) < 1e-8:
            x += v * dt * np.cos(theta)
            y += v * dt * np.sin(theta)
        else:
            radius = v / omega
            x += radius * (np.sin(theta + omega * dt) - np.sin(theta))
            y += radius * (-np.cos(theta + omega * dt) + np.cos(theta))
            theta = wrap_angle(theta + omega * dt)
        self.pose = np.array([x, y, theta])
        return self.pose.copy()

    def twist(self, v_left, v_right):
        """(v, omega) body twist of the current wheel speeds."""
        v = 0.5 * (float(v_left) + float(v_right))
        return v, (float(v_right) - float(v_left)) / self.wheel_base


class OmniDriveOdometry:
    """Pose integration for the omni base from body-frame twist commands."""

    def __init__(self, initial_pose=(0.0, 0.0, 0.0)):
        self.pose = np.asarray(initial_pose, dtype=float).copy()

    def update(self, vx_body, vy_body, omega, dt):
        """Integrate a body twist over dt; returns the world pose."""
        x, y, theta = self.pose
        c, s = np.cos(theta), np.sin(theta)
        x += dt * (c * vx_body - s * vy_body)
        y += dt * (s * vx_body + c * vy_body)
        theta = wrap_angle(theta + omega * dt)
        self.pose = np.array([x, y, theta])
        return self.pose.copy()
