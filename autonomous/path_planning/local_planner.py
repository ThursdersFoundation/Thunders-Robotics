"""Local planner - collision-aware velocity selection near the robot.

Wraps the dynamic-window approach (from ``obstacle_avoidance``) with a
"carrot" scheme: the global path is trimmed to a nearby intermediate
goal, and the DWA picks a safe velocity command that makes progress
toward it.  Runs at control rate, unlike the global planner.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

from ..localization.pose_estimator import Point2D, Pose, Twist
from ..mapping.occupancy_grid import OccupancyGrid
from ..obstacle_avoidance.dynamic_window_approach import DynamicWindowApproach
from ..obstacle_avoidance.obstacle_tracker import TrackedObstacle
from .planner_config import LocalPlannerConfig


class LocalPlanner:
    """Turns a global path into per-cycle velocity commands."""

    def __init__(self, config: Optional[LocalPlannerConfig] = None):
        self.config = config if config is not None else LocalPlannerConfig()
        self._dwa = DynamicWindowApproach(self.config)
        self._carrot_distance = 1.0     # metres of path fed to the DWA
        self.last_command: Optional[Twist] = None

    # ------------------------------------------------------------------ #
    def set_carrot_distance(self, distance: float) -> None:
        """How far ahead on the path the local goal is pulled."""
        if distance <= 0.0:
            raise ValueError("carrot distance must be positive")
        self._carrot_distance = distance

    def compute_velocity_command(self, pose: Pose, current_twist: Twist,
                                 path: List[Point2D],
                                 grid: Optional[OccupancyGrid] = None,
                                 tracked_obstacles: Optional[List[TrackedObstacle]] = None
                                 ) -> Tuple[Twist, bool]:
        """Returns ``(command, goal_reached)``.

        The command steers toward the carrot point while respecting the
        dynamic window and obstacles; ``goal_reached`` flags when the
        robot is within tolerance of the path end.
        """
        if not path:
            self.last_command = Twist(0.0, 0.0)
            return self.last_command, True

        carrot, at_end = self._carrot_point(pose, path)
        result = self._dwa.compute(pose, current_twist, carrot, grid,
                                   tracked_obstacles)
        self.last_command = Twist(result.linear, result.angular)
        return self.last_command, at_end

    # ------------------------------------------------------------------ #
    def _carrot_point(self, pose: Pose, path: List[Point2D]
                      ) -> Tuple[Point2D, bool]:
        """Nearest path point, advanced by the carrot distance."""
        cfg = self.config
        nearest_idx, nearest_dist = 0, math.inf
        for idx, point in enumerate(path):
            d = math.hypot(point.x - pose.x, point.y - pose.y)
            if d < nearest_dist:
                nearest_idx, nearest_dist = idx, d

        goal = path[-1]
        distance_to_goal = math.hypot(goal.x - pose.x, goal.y - pose.y)
        if distance_to_goal <= max(cfg.robot_radius, 0.15):
            return goal, True

        remaining = self._carrot_distance
        idx = nearest_idx
        while idx < len(path) - 1 and remaining > 0.0:
            step = path[idx].distance_to(path[idx + 1])
            if step > remaining:
                ratio = remaining / step
                return Point2D(
                    path[idx].x + ratio * (path[idx + 1].x - path[idx].x),
                    path[idx].y + ratio * (path[idx + 1].y - path[idx].y),
                ), False
            remaining -= step
            idx += 1
        return path[-1], False
