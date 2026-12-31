"""Pure-pursuit path tracking controller.

Drives the robot along a geometric path with the classic pure-pursuit
curvature law κ = 2·y_L / L² (lookahead point in body frame), layered
with practical behaviours:

* rotate-in-place when the lookahead sits far off-heading;
* curvature-based slowdown (v / (1 + k·|κ|)) and goal deceleration
  (v ≤ √(2·a·d));
* final orientation alignment within the goal tolerance.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional

from ..localization.coordinate_transform import angle_difference
from ..localization.pose_estimator import Point2D, Pose, Twist
from .navigation_config import ControllerConfig
from . import navigation_utils as nav_utils

from typing import TYPE_CHECKING
if TYPE_CHECKING:  # pragma: no cover - typing only
    from ..mapping.occupancy_grid import OccupancyGrid


@dataclass
class ControlCommand:
    """One controller output cycle."""
    linear: float
    angular: float
    done: bool = False
    reason: str = "tracking"

    @property
    def twist(self) -> Twist:
        return Twist(self.linear, self.angular)


class PurePursuitController:
    """Tracks a path with adaptive lookahead."""

    def __init__(self, config: Optional[ControllerConfig] = None):
        self.config = config if config is not None else ControllerConfig()
        self._goal_yaw: Optional[float] = None

    # ------------------------------------------------------------------ #
    def set_goal_yaw(self, yaw: Optional[float]) -> None:
        """Optional final heading to hold at the goal (None skips it)."""
        self._goal_yaw = yaw

    def compute_command(self, pose: Pose, current: Twist,
                        path: List[Point2D],
                        grid: Optional["OccupancyGrid"] = None
                        ) -> ControlCommand:
        cfg = self.config
        if len(path) < 2:
            return ControlCommand(0.0, 0.0, done=True, reason="no path")

        goal = path[-1]
        distance_to_goal = nav_utils.distance_to_point(pose, goal)

        # ---- Goal reached? ------------------------------------------- #
        if distance_to_goal <= cfg.goal_xy_tolerance:
            if self._goal_yaw is not None:
                yaw_error = angle_difference(self._goal_yaw, pose.theta)
                if abs(yaw_error) <= cfg.goal_yaw_tolerance:
                    return ControlCommand(0.0, 0.0, done=True,
                                          reason="goal + yaw reached")
                rate = max(-cfg.final_yaw_slow_speed,
                           min(cfg.final_yaw_slow_speed, yaw_error))
                return ControlCommand(0.0, rate, reason="aligning yaw")
            return ControlCommand(0.0, 0.0, done=True, reason="goal reached")

        # ---- Pick the lookahead point --------------------------------- #
        lookahead = max(cfg.min_lookahead,
                        min(cfg.lookahead_distance, distance_to_goal))
        target = nav_utils.lookahead_point(path, pose, lookahead)
        target = self._ensure_visible(pose, path, target, lookahead, grid)

        # Body-frame target.
        dx, dy = target.x - pose.x, target.y - pose.y
        bearing = math.atan2(dy, dx)
        heading_error = angle_difference(bearing, pose.theta)

        # ---- Far off-heading: rotate in place first ------------------- #
        if abs(heading_error) > cfg.rotate_threshold:
            rate = max(-cfg.max_yaw_rate,
                       min(cfg.max_yaw_rate, 0.7 * heading_error))
            return ControlCommand(0.0, rate, reason="rotating to path")

        # ---- Pure pursuit --------------------------------------------- #
        cos_t, sin_t = math.cos(pose.theta), math.sin(pose.theta)
        x_local = cos_t * dx + sin_t * dy
        y_local = -sin_t * dx + cos_t * dy
        l_sq = max(x_local * x_local + y_local * y_local, 1e-6)
        curvature = 2.0 * y_local / l_sq
        angular = curvature

        speed = cfg.max_speed / (1.0 + cfg.curvature_slowdown * abs(curvature))
        # The robot must be able to actually turn that fast:
        # v <= w_max / |kappa| keeps the tracking dynamically feasible.
        if abs(curvature) > 1e-6:
            speed = min(speed, cfg.max_yaw_rate / abs(curvature))
        # Decelerate into the goal: v <= sqrt(2 a d) with a ~ max/1.0.
        speed = min(speed, math.sqrt(2.0 * 0.5 * distance_to_goal))
        speed = max(0.05, speed)

        angular = max(-cfg.max_yaw_rate, min(cfg.max_yaw_rate, angular))
        return ControlCommand(speed, angular)

    # ------------------------------------------------------------------ #
    def _ensure_visible(self, pose: Pose, path: List[Point2D],
                        target: Point2D, lookahead: float, grid) -> Point2D:
        """Fall back to nearer path points when the lookahead point is
        not reachable by a footprint-safe straight line (prevents
        pure-pursuit corner cutting).

        With no grid this is a no-op.
        """
        if grid is None:
            return target
        radius = self.config.robot_radius
        if self._segment_free(grid, pose.position(), target, radius):
            return target
        for fraction in (0.7, 0.5, 0.35, 0.25):
            candidate = nav_utils.lookahead_point(path, pose,
                                                  max(lookahead * fraction,
                                                      0.1))
            if self._segment_free(grid, pose.position(), candidate, radius):
                return candidate
        _, closest, _ = nav_utils.closest_point_on_path(path, pose)
        return closest

    @staticmethod
    def _segment_free(grid, a: Point2D, b: Point2D,
                      robot_radius: float = 0.20) -> bool:
        """Circle-aware line-of-sight: the robot's whole footprint must
        fit along the segment, not just its centre line."""
        import math as _math
        length = _math.hypot(b.x - a.x, b.y - a.y)
        if length < 1e-9:
            return True
        steps = max(1, int(length / max(grid.resolution * 0.5, 1e-6)))
        reach = int(_math.ceil(robot_radius / grid.resolution))
        for i in range(steps + 1):
            t = i / steps
            x = a.x + t * (b.x - a.x)
            y = a.y + t * (b.y - a.y)
            col, row = grid.world_to_grid(x, y)
            for r in range(max(0, row - reach),
                           min(grid.height, row + reach + 1)):
                for c in range(max(0, col - reach),
                               min(grid.width, col + reach + 1)):
                    if not grid.is_occupied(c, r):
                        continue
                    wx, wy = grid.grid_to_world(c, r)
                    if _math.hypot(wx - x, wy - y) <= robot_radius:
                        return False
        return True

    # ------------------------------------------------------------------ #
    def reset(self) -> None:
        self._goal_yaw = None
