"""Dead-reckoning pose propagation with drift tracking.

Integrates body velocities without any absolute correction, exactly like
classic dead reckoning, and accumulates a simple drift estimate from the
assumed motion noise so higher layers can decide when a correction
(GPS / SLAM / landmarks) becomes necessary.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional

from .pose_estimator import Pose, Twist
from .coordinate_transform import normalize_angle


class DeadReckoning:
    """Velocity-integration-only pose tracker.

    Parameters
    ----------
    sigma_v, sigma_w:
        Standard deviation of the noise on the measured linear/angular
        velocity per sqrt-second; used for the drift estimate.
    """

    def __init__(self, initial_pose: Optional[Pose] = None,
                 sigma_v: float = 0.02, sigma_w: float = 0.02):
        self._pose = initial_pose if initial_pose is not None else Pose()
        self._twist = Twist()
        self.sigma_v = sigma_v
        self.sigma_w = sigma_w
        self.elapsed_time = 0.0
        self._var_x = 0.0
        self._var_y = 0.0
        self._var_theta = 0.0

    # ------------------------------------------------------------------ #
    # Propagation
    # ------------------------------------------------------------------ #
    def update(self, twist: Twist, dt: float) -> Pose:
        """Integrate ``twist`` for ``dt`` seconds (unicycle model)."""
        if dt <= 0.0:
            return self._pose
        self._twist = Twist(twist.linear, twist.angular)
        v, w = twist.linear, twist.angular
        if abs(w) < 1e-9:
            new_x = self._pose.x + v * dt * math.cos(self._pose.theta)
            new_y = self._pose.y + v * dt * math.sin(self._pose.theta)
            new_theta = self._pose.theta
        else:
            new_x = self._pose.x + (v / w) * (
                math.sin(self._pose.theta + w * dt)
                - math.sin(self._pose.theta))
            new_y = self._pose.y - (v / w) * (
                math.cos(self._pose.theta + w * dt)
                - math.cos(self._pose.theta))
            new_theta = self._pose.theta + w * dt
        self._pose = Pose(new_x, new_y, normalize_angle(new_theta))

        # Grow the uncertainty ellipse.  Heading uncertainty contributes
        # along-track error proportional to travelled distance.
        travelled = abs(v) * dt
        self._var_theta += (self.sigma_w ** 2) * dt
        self._var_x += (self.sigma_v ** 2) * travelled \
            + travelled ** 2 * self._var_theta
        self._var_y += (self.sigma_v ** 2) * travelled \
            + travelled ** 2 * self._var_theta
        self.elapsed_time += dt
        return self._pose

    # ------------------------------------------------------------------ #
    # Queries
    # ------------------------------------------------------------------ #
    def get_pose(self) -> Pose:
        return Pose(self._pose.x, self._pose.y, self._pose.theta)

    def get_velocity(self) -> Twist:
        return Twist(self._twist.linear, self._twist.angular)

    def estimated_drift(self) -> float:
        """1-sigma position drift estimate (meters)."""
        return math.sqrt(self._var_x + self._var_y)

    def needs_correction(self, tolerance: float = 0.30) -> bool:
        """True once the drift estimate exceeds ``tolerance`` meters."""
        return self.estimated_drift() > tolerance

    def reset(self, pose: Optional[Pose] = None) -> None:
        self._pose = pose if pose is not None else Pose()
        self._twist = Twist()
        self.elapsed_time = 0.0
        self._var_x = self._var_y = self._var_theta = 0.0
