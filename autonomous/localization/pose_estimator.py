"""Shared geometric types and multi-source pose estimation.

This module defines the common geometry vocabulary used across the
Thunders Robotics autonomous stack (:class:`Point2D`, :class:`Pose`,
:class:`Twist`) and a :class:`PoseEstimator` that fuses several named
pose sources (odometry, GPS, SLAM, ...) preferring the freshest, most
confident one.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


@dataclass
class Point2D:
    """A point in a 2D plane."""

    x: float = 0.0
    y: float = 0.0

    def distance_to(self, other: "Point2D") -> float:
        return math.hypot(self.x - other.x, self.y - other.y)

    def to_tuple(self) -> Tuple[float, float]:
        return (self.x, self.y)

    @classmethod
    def from_tuple(cls, values: Tuple[float, float]) -> "Point2D":
        return cls(x=float(values[0]), y=float(values[1]))

    def __repr__(self) -> str:  # pragma: no cover - debug helper
        return f"Point2D({self.x:.3f}, {self.y:.3f})"


@dataclass
class Pose:
    """Position and orientation (yaw, radians) in a 2D world frame."""

    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    def position(self) -> Point2D:
        return Point2D(self.x, self.y)

    def position_distance_to(self, other: "Pose") -> float:
        return math.hypot(self.x - other.x, self.y - other.y)

    def angular_distance_to(self, other: "Pose") -> float:
        """Absolute heading difference wrapped to [0, pi]."""
        diff = (self.theta - other.theta + math.pi) % (2.0 * math.pi) - math.pi
        return abs(diff)

    def is_close(self, other: "Pose", xy_tolerance: float = 0.05,
                 theta_tolerance: float = 0.05) -> bool:
        return (self.position_distance_to(other) <= xy_tolerance
                and self.angular_distance_to(other) <= theta_tolerance)

    def to_tuple(self) -> Tuple[float, float, float]:
        return (self.x, self.y, self.theta)

    @classmethod
    def from_tuple(cls, values) -> "Pose":
        return cls(x=float(values[0]), y=float(values[1]),
                   theta=float(values[2]) if len(values) > 2 else 0.0)

    def __repr__(self) -> str:  # pragma: no cover - debug helper
        return f"Pose({self.x:.3f}, {self.y:.3f}, {math.degrees(self.theta):.1f}deg)"


@dataclass
class Twist:
    """Velocity of a differential-drive / unicycle robot."""

    linear: float = 0.0   # m/s (forward positive)
    angular: float = 0.0  # rad/s (counter-clockwise positive)

    def to_tuple(self) -> Tuple[float, float]:
        return (self.linear, self.angular)

    @classmethod
    def from_tuple(cls, values) -> "Twist":
        return cls(linear=float(values[0]), angular=float(values[1]))


@dataclass
class _SourceRecord:
    """Internal bookkeeping for one pose source."""

    pose: Pose
    timestamp: float
    covariance: float  # scalar confidence: lower is better


class PoseEstimator:
    """Fuses multiple named pose sources.

    Each source registers pose updates with a timestamp and a scalar
    covariance (confidence).  :meth:`get_pose` returns the pose from the
    freshest in-date source with the lowest covariance, optionally
    extrapolated forward with dead reckoning using the latest twist.
    """

    def __init__(self, source_timeout: float = 1.0):
        self.source_timeout = source_timeout
        self._sources: Dict[str, _SourceRecord] = {}
        self._last_twist = Twist()

    # ------------------------------------------------------------------ #
    # Updates
    # ------------------------------------------------------------------ #
    def update(self, source: str, pose: Pose, timestamp: Optional[float] = None,
               covariance: float = 1.0) -> None:
        """Register a new pose from a named source."""
        if covariance < 0.0:
            raise ValueError("covariance must be non-negative")
        self._sources[source] = _SourceRecord(
            pose=pose,
            timestamp=timestamp if timestamp is not None else time.time(),
            covariance=max(covariance, 1e-9),
        )

    def update_twist(self, twist: Twist) -> None:
        """Provide the latest commanded/measured velocity for extrapolation."""
        self._last_twist = twist

    # ------------------------------------------------------------------ #
    # Queries
    # ------------------------------------------------------------------ #
    def _valid_records(self, now: float) -> List[Tuple[str, _SourceRecord]]:
        records = [(name, rec) for name, rec in self._sources.items()
                   if now - rec.timestamp <= self.source_timeout]
        # Freshest first; on ties, lower covariance wins.
        records.sort(key=lambda item: (item[1].timestamp, item[1].covariance),
                     reverse=True)
        return records

    def get_best_source(self, now: Optional[float] = None) -> Optional[str]:
        now = now if now is not None else time.time()
        records = self._valid_records(now)
        return records[0][0] if records else None

    def get_pose(self, now: Optional[float] = None) -> Optional[Pose]:
        """Best available pose, or ``None`` if every source has expired."""
        now = now if now is not None else time.time()
        records = self._valid_records(now)
        if not records:
            return None
        # Among the sources updated within the last 20% of the timeout,
        # pick the one with the lowest covariance.
        recent = [rec for _, rec in records
                  if now - rec.timestamp <= 0.2 * self.source_timeout]
        pool = recent if recent else [records[0][1]]
        best = min(pool, key=lambda rec: rec.covariance)
        return Pose(best.pose.x, best.pose.y, best.pose.theta)

    def extrapolate(self, dt: float) -> Optional[Pose]:
        """Dead-reckon the best pose forward by ``dt`` using the last twist."""
        pose = self.get_pose()
        if pose is None:
            return None
        v, w = self._last_twist.linear, self._last_twist.angular
        if abs(w) < 1e-9:
            return Pose(pose.x + v * dt * math.cos(pose.theta),
                        pose.y + v * dt * math.sin(pose.theta),
                        pose.theta)
        return Pose(pose.x + (v / w) * (math.sin(pose.theta + w * dt)
                                        - math.sin(pose.theta)),
                    pose.y - (v / w) * (math.cos(pose.theta + w * dt)
                                        - math.cos(pose.theta)),
                    pose.theta + w * dt)

    def known_sources(self) -> List[str]:
        return sorted(self._sources.keys())

    def reset(self) -> None:
        self._sources.clear()
        self._last_twist = Twist()
