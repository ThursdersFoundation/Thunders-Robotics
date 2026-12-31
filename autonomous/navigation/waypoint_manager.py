"""Waypoint management - mission legs and reach detection.

A :class:`Waypoint` is a position (plus optional heading, tolerance and
name); the :class:`WaypointManager` holds the ordered mission list,
detects arrivals from the live pose and advances the mission, with
optional looping.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple, Union

from ..localization.pose_estimator import Point2D, Pose


@dataclass
class Waypoint:
    """One mission leg target."""
    position: Point2D
    yaw: Optional[float] = None     # final heading to hold (rad); None = skip
    tolerance: float = 0.15         # m
    name: str = ""

    @classmethod
    def at(cls, x: float, y: float, yaw: Optional[float] = None,
           tolerance: float = 0.15, name: str = "") -> "Waypoint":
        return cls(Point2D(x, y), yaw, tolerance, name)

    def to_tuple(self) -> Tuple[float, float, Optional[float]]:
        return (self.position.x, self.position.y, self.yaw)

    @classmethod
    def from_tuple(cls, values) -> "Waypoint":
        x, y = float(values[0]), float(values[1])
        yaw = float(values[2]) if len(values) > 2 and values[2] is not None \
            else None
        return cls(Point2D(x, y), yaw)

    def __repr__(self) -> str:  # pragma: no cover - debug helper
        return (f"Waypoint({self.name or '-'} @ "
                f"({self.position.x:.2f}, {self.position.y:.2f}))")


@dataclass
class WaypointEvent:
    """Emitted when a waypoint is reached."""
    waypoint: Waypoint
    index: int
    final: bool  # True when it was the last waypoint of the pass


class WaypointManager:
    """Ordered waypoint list with reach detection and advancement."""

    def __init__(self, loop: bool = False):
        self.waypoints: List[Waypoint] = []
        self.loop = loop
        self._current_index = 0
        self._completed_passes = 0
        self._reached: List[bool] = []

    # ------------------------------------------------------------------ #
    # Mission construction
    # ------------------------------------------------------------------ #
    def add(self, waypoint: Union[Waypoint, Tuple[float, float]]) -> Waypoint:
        if isinstance(waypoint, tuple):
            waypoint = Waypoint.from_tuple(waypoint)
        self.waypoints.append(waypoint)
        self._reached.append(False)
        return waypoint

    def insert(self, index: int,
               waypoint: Union[Waypoint, Tuple[float, float]]) -> None:
        if isinstance(waypoint, tuple):
            waypoint = Waypoint.from_tuple(waypoint)
        index = max(0, min(index, len(self.waypoints)))
        self.waypoints.insert(index, waypoint)
        self._reached.insert(index, False)
        if index <= self._current_index:
            self._current_index += 1

    def remove(self, index: int) -> Waypoint:
        waypoint = self.waypoints.pop(index)
        self._reached.pop(index)
        if index < self._current_index:
            self._current_index -= 1
        elif self._current_index >= len(self.waypoints):
            self._current_index = max(0, len(self.waypoints) - 1)
        return waypoint

    def clear(self) -> None:
        self.waypoints.clear()
        self._reached.clear()
        self._current_index = 0
        self._completed_passes = 0

    # ------------------------------------------------------------------ #
    # Queries
    # ------------------------------------------------------------------ #
    @property
    def current(self) -> Optional[Waypoint]:
        if self._current_index < len(self.waypoints):
            return self.waypoints[self._current_index]
        return None

    @property
    def current_index(self) -> int:
        return self._current_index

    @property
    def reached_all(self) -> bool:
        return bool(self.waypoints) and \
            self._current_index >= len(self.waypoints)

    @property
    def completed_passes(self) -> int:
        return self._completed_passes

    @property
    def progress(self) -> float:
        """Fraction of the current pass completed (0..1)."""
        if not self.waypoints:
            return 1.0
        return min(1.0, self._current_index / len(self.waypoints))

    def remaining(self) -> List[Waypoint]:
        return self.waypoints[self._current_index:]

    # ------------------------------------------------------------------ #
    # Progression
    # ------------------------------------------------------------------ #
    def update(self, pose: Pose) -> List[WaypointEvent]:
        """Check the current waypoint against ``pose``; advance on arrival.

        Returns the events produced this cycle (possibly several when
        waypoints coincide with the robot position).
        """
        events: List[WaypointEvent] = []
        while self.current is not None:
            waypoint = self.current
            xy_ok = pose.position_distance_to(
                Pose(waypoint.position.x, waypoint.position.y)) <= \
                waypoint.tolerance
            yaw_ok = waypoint.yaw is None or \
                abs(pose.angular_distance_to(
                    Pose(0.0, 0.0, waypoint.yaw))) <= 0.15
            if not (xy_ok and yaw_ok):
                break
            final = self._current_index == len(self.waypoints) - 1
            events.append(WaypointEvent(waypoint, self._current_index, final))
            self._current_index += 1
            if self._current_index >= len(self.waypoints):
                self._completed_passes += 1
                if self.loop:
                    self._current_index = 0  # start a new pass
                    break
        return events

    def skip(self) -> Optional[Waypoint]:
        """Force-advance past the current waypoint."""
        skipped = self.current
        if self.current is not None:
            self._current_index += 1
            if self._current_index >= len(self.waypoints):
                self._completed_passes += 1
                if self.loop:
                    self._current_index = 0
        return skipped

    def reset(self) -> None:
        self._current_index = 0
        self._completed_passes = 0
        self._reached = [False] * len(self.waypoints)
