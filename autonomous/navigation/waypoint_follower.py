"""Waypoint follower - drives the robot through a waypoint mission.

Combines :class:`WaypointManager` (mission bookkeeping) with the
:class:`PurePursuitController` (path tracking): each cycle builds a
straight-line path from the robot to the current waypoint, asks the
controller for a command, feeds the pose into the manager and detects
stalls so higher layers can trigger recovery.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
import time
from typing import List, Optional

from ..localization.pose_estimator import Point2D, Pose, Twist
from .navigation_controller import (ControlCommand, PurePursuitController)
from .waypoint_manager import Waypoint, WaypointManager

from typing import TYPE_CHECKING
if TYPE_CHECKING:  # pragma: no cover - typing only
    from ..mapping.occupancy_grid import OccupancyGrid


class WaypointFollower:
    """Sequential waypoint mission driver."""

    def __init__(self, waypoint_manager: Optional[WaypointManager] = None,
                 controller: Optional[PurePursuitController] = None):
        self.manager = waypoint_manager if waypoint_manager is not None \
            else WaypointManager()
        self.controller = controller if controller is not None \
            else PurePursuitController()

        self._position_history: List[tuple] = []  # (monotonic_time, x, y)
        self._stalled_since: Optional[float] = None
        self.stall_timeout: float = 3.0

    # ------------------------------------------------------------------ #
    def update(self, pose: Pose, current: Twist,
               grid: Optional["OccupancyGrid"] = None) -> ControlCommand:
        """One control cycle toward the current waypoint.

        ``grid`` (optional) enables line-of-sight checks in the
        controller so legs never cut through obstacles.
        """
        self._record_position(pose)
        waypoint = self.manager.current

        if waypoint is None:
            return ControlCommand(0.0, 0.0, done=True, reason="mission done")

        # Straight-line "path" for this leg; the navigation manager can
        # substitute a planned path when obstacles make legs unflyable.
        self.controller.set_goal_yaw(waypoint.yaw)
        command = self.controller.compute_command(
            pose, current, [Point2D(pose.x, pose.y), waypoint.position],
            grid)

        # Feed pose into the mission bookkeeping.
        events = self.manager.update(pose)
        if events and self.manager.current is None:
            return ControlCommand(0.0, 0.0, done=True, reason="mission done")

        if command.done and self.manager.current is not None:
            # Controller satisfied its tolerance but the manager has not
            # (tighter waypoint tolerance or yaw requirement): keep the
            # mission going with the last command.
            return ControlCommand(command.linear, command.angular,
                                  done=False, reason="refining waypoint")
        return command

    # ------------------------------------------------------------------ #
    # Stall detection
    # ------------------------------------------------------------------ #
    @property
    def is_stalled(self) -> bool:
        """True when the robot stopped making progress for a while."""
        return self._stalled_since is not None

    def _record_position(self, pose: Pose) -> None:
        now = time.monotonic()
        self._position_history.append((now, pose.x, pose.y))
        # Keep the last `stall_timeout` seconds of history.
        cutoff = now - max(self.stall_timeout, 0.5)
        self._position_history = [entry for entry in self._position_history
                                  if entry[0] >= cutoff]
        if len(self._position_history) < 2:
            self._stalled_since = None
            return
        first = self._position_history[0]
        displacement = math.hypot(pose.x - first[1], pose.y - first[2])
        span = now - first[0]
        if span >= self.stall_timeout * 0.9 and displacement < 0.05:
            if self._stalled_since is None:
                self._stalled_since = now
        else:
            self._stalled_since = None

    # ------------------------------------------------------------------ #
    def reset(self) -> None:
        self.manager.reset()
        self.controller.reset()
        self._position_history.clear()
        self._stalled_since = None
