"""Wheel odometry for differential-drive robots.

Integrates wheel encoder readings (or direct twist measurements) into a
running pose estimate using the unicycle motion model with midpoint
( Runge-Kutta 2 ) integration, and tracks cumulative distance travelled.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

from .pose_estimator import Pose, Twist


class WheelOdometry:
    """Pose integration for a differential-drive base.

    Parameters
    ----------
    track_width:
        Distance between the two drive wheels (meters).
    wheel_radius:
        Radius of a drive wheel (meters); used only by
        :meth:`update_wheel_ticks` to convert encoder ticks to distance.
    ticks_per_rev:
        Encoder ticks per wheel revolution.
    initial_pose:
        Starting pose of the robot.
    """

    def __init__(self, track_width: float, wheel_radius: float = 0.05,
                 ticks_per_rev: int = 360, initial_pose: Optional[Pose] = None):
        if track_width <= 0.0:
            raise ValueError("track_width must be positive")
        self.track_width = track_width
        self.wheel_radius = wheel_radius
        self.ticks_per_rev = ticks_per_rev

        self._pose = initial_pose if initial_pose is not None else Pose()
        self._twist = Twist()
        self.distance_travelled = 0.0
        self.total_rotation = 0.0

    # ------------------------------------------------------------------ #
    # Updates
    # ------------------------------------------------------------------ #
    def update_wheel_distances(self, left_distance: float,
                               right_distance: float,
                               dt: Optional[float] = None) -> Pose:
        """Integrate travelled wheel distances (meters) since the last call."""
        if dt is not None and dt > 0.0:
            v = 0.5 * (right_distance + left_distance) / dt
            w = (right_distance - left_distance) / (self.track_width * dt)
            self._twist = Twist(v, w)
        return self._integrate(left_distance, right_distance)

    def update_wheel_ticks(self, left_ticks: float, right_ticks: float,
                           dt: Optional[float] = None) -> Pose:
        """Encoder-tick convenience wrapper around the distance update."""
        metres_per_tick = 2.0 * math.pi * self.wheel_radius / self.ticks_per_rev
        return self.update_wheel_distances(left_ticks * metres_per_tick,
                                           right_ticks * metres_per_tick,
                                           dt)

    def update_twist(self, twist: Twist, dt: float) -> Pose:
        """Integrate a measured/commanded twist for ``dt`` seconds."""
        if dt <= 0.0:
            return self._pose
        self._twist = Twist(twist.linear, twist.angular)
        left = (twist.linear - 0.5 * twist.angular * self.track_width) * dt
        right = (twist.linear + 0.5 * twist.angular * self.track_width) * dt
        return self._integrate(left, right)

    def _integrate(self, left_distance: float, right_distance: float) -> Pose:
        d_center = 0.5 * (right_distance + left_distance)
        d_theta = (right_distance - left_distance) / self.track_width
        if abs(d_theta) < 1e-12:
            self._pose = Pose(
                x=self._pose.x + d_center * math.cos(self._pose.theta),
                y=self._pose.y + d_center * math.sin(self._pose.theta),
                theta=self._pose.theta,
            )
        else:
            mid_theta = self._pose.theta + 0.5 * d_theta
            self._pose = Pose(
                x=self._pose.x + d_center * math.cos(mid_theta),
                y=self._pose.y + d_center * math.sin(mid_theta),
                theta=self._pose.theta + d_theta,
            )
        self.distance_travelled += abs(d_center)
        self.total_rotation += abs(d_theta)
        return self._pose

    # ------------------------------------------------------------------ #
    # Queries
    # ------------------------------------------------------------------ #
    def get_pose(self) -> Pose:
        return Pose(self._pose.x, self._pose.y, self._pose.theta)

    def get_velocity(self) -> Twist:
        """Most recent twist estimate (from the last update with a ``dt``)."""
        return Twist(self._twist.linear, self._twist.angular)

    def reset(self, pose: Optional[Pose] = None) -> None:
        self._pose = pose if pose is not None else Pose()
        self._twist = Twist()
        self.distance_travelled = 0.0
        self.total_rotation = 0.0
