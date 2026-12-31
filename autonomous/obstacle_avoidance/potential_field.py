"""Artificial potential field navigation.

Attractive force pulls the robot toward the goal; repulsive forces from
occupied cells and tracked obstacles push it away.  The resulting force
vector becomes a velocity command.

Classic limitation acknowledged: local minima (e.g. obstacle directly
between robot and goal).  A stuck-detector adds a tangential nudge when
the robot keeps commanding motion but stops making progress; otherwise
prefer the DWA for maze-like scenes.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

from ..localization.coordinate_transform import angle_difference
from ..localization.pose_estimator import Point2D, Pose, Twist
from ..mapping.occupancy_grid import OccupancyGrid
from .obstacle_tracker import TrackedObstacle


@dataclass
class PotentialFieldConfig:
    k_attractive: float = 1.2          # N/kg toward goal
    k_repulsive: float = 0.8           # N/kg away from obstacles
    influence_radius: float = 1.0      # m: obstacles act within this
    max_force: float = 2.0             # clamp on total force
    max_speed: float = 0.8             # m/s
    max_yaw_rate: float = 1.5          # rad/s
    goal_tolerance: float = 0.15       # m
    stuck_window: int = 20             # cycles considered for stuck detection
    stuck_min_progress: float = 0.05   # m of movement expected per window
    tangential_boost: float = 0.5      # extra sideways force when stuck


class PotentialField:
    """Force-field steering with a simple local-minimum escape."""

    def __init__(self, config: Optional[PotentialFieldConfig] = None):
        self.config = config if config is not None else PotentialFieldConfig()
        self._recent_positions: List[Point2D] = []
        self.last_force = (0.0, 0.0)

    # ------------------------------------------------------------------ #
    def compute_force(self, pose: Pose, goal: Point2D,
                      grid: Optional[OccupancyGrid] = None,
                      tracks: Optional[Sequence[TrackedObstacle]] = None
                      ) -> Point2D:
        """Total force on the robot at ``pose``."""
        cfg = self.config

        # Attractive.
        att_x = cfg.k_attractive * (goal.x - pose.x)
        att_y = cfg.k_attractive * (goal.y - pose.y)
        att_mag = math.hypot(att_x, att_y)
        if att_mag > cfg.max_force:
            att_x *= cfg.max_force / att_mag
            att_y *= cfg.max_force / att_mag

        # Repulsive from grid cells.
        rep_x = rep_y = 0.0
        if grid is not None:
            rep_x, rep_y = self._grid_repulsion(pose, grid)

        # Repulsive from tracked obstacles (treated as discs).
        for track in (tracks or []):
            dx, dy = pose.x - track.position.x, pose.y - track.position.y
            dist = max(math.hypot(dx, dy), 1e-6)
            if dist > cfg.influence_radius + track.radius:
                continue
            d0 = cfg.influence_radius + track.radius
            magnitude = (cfg.k_repulsive * (1.0 / dist - 1.0 / d0)
                         / (dist * dist))
            rep_x += magnitude * dx / dist
            rep_y += magnitude * dy / dist

        fx, fy = att_x + rep_x, att_y + rep_y

        # Local-minimum escape: if stuck, rotate the field tangentially.
        if self._is_stuck(pose):
            boost = cfg.tangential_boost
            fx, fy = fx - boost * fy, fy + boost * fx

        self.last_force = (fx, fy)
        return Point2D(fx, fy)

    def compute_command(self, pose: Pose, goal: Point2D, dt: float,
                        grid: Optional[OccupancyGrid] = None,
                        tracks: Optional[Sequence[TrackedObstacle]] = None
                        ) -> Twist:
        """Convert the field into a (v, w) command."""
        cfg = self.config
        self._remember_position(pose)
        if math.hypot(goal.x - pose.x, goal.y - pose.y) <= cfg.goal_tolerance:
            return Twist(0.0, 0.0)

        force = self.compute_force(pose, goal, grid, tracks)
        magnitude = math.hypot(force.x, force.y)
        if magnitude < 1e-6:
            return Twist(0.0, 0.0)
        if magnitude > cfg.max_force:
            force = Point2D(force.x * cfg.max_force / magnitude,
                            force.y * cfg.max_force / magnitude)
            magnitude = cfg.max_force

        force_angle = math.atan2(force.y, force.x)
        heading_alignment = math.cos(angle_difference(force_angle,
                                                      pose.theta))
        # Only drive forward when the force roughly agrees with heading.
        v = cfg.max_speed * (magnitude / cfg.max_force) * \
            max(0.0, heading_alignment)
        w = angle_difference(force_angle, pose.theta) / max(dt, 1e-3)
        w = max(-cfg.max_yaw_rate, min(cfg.max_yaw_rate, w))
        return Twist(v, w)

    # ------------------------------------------------------------------ #
    def _grid_repulsion(self, pose: Pose, grid: OccupancyGrid):
        cfg = self.config
        col, row = grid.world_to_grid(pose.x, pose.y)
        reach = int(math.ceil(cfg.influence_radius / grid.resolution)) + 1
        fx = fy = 0.0
        for r in range(max(0, row - reach),
                       min(grid.height, row + reach + 1)):
            for c in range(max(0, col - reach),
                           min(grid.width, col + reach + 1)):
                if not grid.is_occupied(c, r):
                    continue
                wx, wy = grid.grid_to_world(c, r)
                dx, dy = pose.x - wx, pose.y - wy
                dist = max(math.hypot(dx, dy), 1e-6)
                if dist > cfg.influence_radius:
                    continue
                magnitude = (cfg.k_repulsive * (1.0 / dist - 1.0 / cfg.influence_radius)
                             / (dist * dist))
                fx += magnitude * dx / dist
                fy += magnitude * dy / dist
        return fx, fy

    def _remember_position(self, pose: Pose) -> None:
        self._recent_positions.append(Point2D(pose.x, pose.y))
        if len(self._recent_positions) > self.config.stuck_window:
            self._recent_positions.pop(0)

    def _is_stuck(self, pose: Pose) -> bool:
        window = self.config.stuck_window
        if len(self._recent_positions) < window:
            return False
        first = self._recent_positions[0]
        displacement = math.hypot(pose.x - first.x, pose.y - first.y)
        # Stuck = field has been pushing for a while but no net motion.
        force_mag = math.hypot(*self.last_force)
        return force_mag > 0.1 and \
            displacement < self.config.stuck_min_progress

    def reset(self) -> None:
        self._recent_positions.clear()
        self.last_force = (0.0, 0.0)
