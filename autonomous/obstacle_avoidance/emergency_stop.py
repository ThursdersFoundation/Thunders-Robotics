"""Emergency stop - last-resort braking layer.

Monitors a rectangular danger corridor in front of the robot sized by
the current stopping distance (v^2 / 2a plus a margin).  Any obstacle
- occupied map cell or tracked obstacle - inside the corridor triggers
a latched stop; release requires the corridor to be clear with extra
hysteresis so the robot does not chatter on the brake.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

from ..localization.pose_estimator import Point2D, Pose, Twist
from ..mapping.occupancy_grid import OccupancyGrid
from .obstacle_config import ObstacleConfig
from .obstacle_tracker import TrackedObstacle


@dataclass
class EmergencyStopState:
    triggered: bool
    stopping_distance: float
    reason: str = ""


class EmergencyStop:
    """Latched emergency braking around a forward corridor."""

    def __init__(self, config: Optional[ObstacleConfig] = None,
                 robot_radius: float = 0.20):
        self.config = config if config is not None else ObstacleConfig()
        self.robot_radius = robot_radius
        self._latched = False
        self.state = EmergencyStopState(False, 0.0)

    # ------------------------------------------------------------------ #
    def update(self, pose: Pose, twist: Twist,
               grid: Optional[OccupancyGrid] = None,
               tracks: Optional[Sequence[TrackedObstacle]] = None
               ) -> EmergencyStopState:
        cfg = self.config
        speed = max(twist.linear, 0.0)
        stopping = speed * speed / (2.0 * cfg.emergency_deceleration) \
            + cfg.emergency_margin
        # Hysteresis: once latched, require a longer clear corridor.
        trigger_length = stopping
        release_length = stopping * cfg.emergency_release_factor \
            if self._latched else trigger_length
        # Corridor is barely wider than the robot: emergency braking is
        # about "can I stop before what is IN MY LANE", not lateral
        # avoidance (that is DWA/VO's job).
        corridor_half_width = self.robot_radius + cfg.emergency_corridor_width

        reason = ""
        hit = self._corridor_blocked(pose, trigger_length, corridor_half_width,
                                     grid, tracks)
        if hit:
            self._latched = True
            reason = hit
        elif self._latched:
            release_hit = self._corridor_blocked(
                pose, release_length, corridor_half_width, grid, tracks)
            if release_hit is None:
                self._latched = False
            else:
                reason = f"waiting for clearance ({release_hit})"

        self.state = EmergencyStopState(self._latched, stopping, reason)
        return self.state

    @property
    def triggered(self) -> bool:
        return self._latched

    # ------------------------------------------------------------------ #
    def _corridor_blocked(self, pose: Pose, length: float,
                          half_width: float, grid, tracks
                          ) -> Optional[str]:
        """Check the body-frame rectangle [0, length] x [-hw, +hw]."""
        if length <= 0.0:
            return None
        # Sample the corridor on a grid of body-frame points.
        step = 0.05
        n_length = max(2, int(math.ceil(length / step)))
        n_width = max(3, int(math.ceil(2.0 * half_width / step)) + 1)

        for i in range(n_length + 1):
            bx = min(i * step, length)
            for j in range(n_width):
                by = -half_width + (2.0 * half_width) * j / max(n_width - 1, 1)
                wx = pose.x + math.cos(pose.theta) * bx \
                    - math.sin(pose.theta) * by
                wy = pose.y + math.sin(pose.theta) * bx \
                    + math.cos(pose.theta) * by
                for track in (tracks or []):
                    if math.hypot(track.position.x - wx,
                                  track.position.y - wy) <= \
                            self.robot_radius + track.radius:
                        return f"track {track.track_id} in corridor"
                if grid is not None:
                    col, row = grid.world_to_grid(wx, wy)
                    if grid.is_in_bounds(col, row) and \
                            grid.is_occupied(col, row):
                        return "obstacle cell in corridor"
        return None

    def reset(self) -> None:
        self._latched = False
        self.state = EmergencyStopState(False, 0.0)
