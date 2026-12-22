# Copyright 2024 Thunders Robotic Team
#
# Pure 2D pose fusion math. No ROS dependencies: unit-testable on any host.

"""Lightweight 2D EKF used by sensor_fusion_node.

State: [x, y, yaw] with per-axis variances. Prediction uses the body twist
from wheel odometry; updates accept an absolute yaw (IMU) and optional
position measurements. It is deliberately simple: the full robot_localization
EKF (config/ekf.yaml in thunders_bringup) is the production alternative.
"""

from __future__ import annotations

import math


def wrap_angle(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


class Pose2DEKF:
    """Minimal 2D pose EKF (x, y, yaw)."""

    def __init__(self,
                 x: float = 0.0,
                 y: float = 0.0,
                 yaw: float = 0.0,
                 pos_var: float = 1e-4,
                 yaw_var: float = 1e-3) -> None:
        self.x = x
        self.y = y
        self.yaw = yaw
        self.pos_var = pos_var
        self.yaw_var = yaw_var

    # ------------------------------------------------------------------ #
    def predict(self, vx: float, vy: float, wz: float, dt: float) -> None:
        """Propagate the state with a body-frame twist."""
        if dt <= 0.0:
            return
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        self.x += (vx * cos_yaw - vy * sin_yaw) * dt
        self.y += (vx * sin_yaw + vy * cos_yaw) * dt
        self.yaw = wrap_angle(self.yaw + wz * dt)

        # Inflate the covariance by the motion uncertainty.
        speed2 = vx * vx + vy * vy
        self.pos_var += (speed2 * dt * dt) * 1e-3 + 1e-6
        self.yaw_var += abs(wz) * dt * 1e-3 + 1e-6

    # ------------------------------------------------------------------ #
    def update_yaw(self, yaw_meas: float, meas_var: float) -> None:
        """Fuse an absolute yaw measurement (e.g. the fused MPU6050 heading)."""
        innovation = wrap_angle(yaw_meas - self.yaw)
        gain = self.yaw_var / (self.yaw_var + max(meas_var, 1e-9))
        self.yaw = wrap_angle(self.yaw + gain * innovation)
        self.yaw_var = (1.0 - gain) * self.yaw_var

    def update_position(self, x_meas: float, y_meas: float,
                        meas_var: float) -> None:
        """Fuse a position measurement (e.g. GPS or a motion-capture fix)."""
        gain = self.pos_var / (self.pos_var + max(meas_var, 1e-9))
        self.x += gain * (x_meas - self.x)
        self.y += gain * (y_meas - self.y)
        self.pos_var = (1.0 - gain) * self.pos_var

    # ------------------------------------------------------------------ #
    def reset(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.yaw = wrap_angle(yaw)
        self.pos_var = 1e-4
        self.yaw_var = 1e-3
