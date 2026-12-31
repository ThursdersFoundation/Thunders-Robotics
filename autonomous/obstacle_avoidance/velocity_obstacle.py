"""Velocity Obstacle (VO) avoidance for dynamic obstacles.

For every candidate (v, w) the robot rollout is checked against each
tracked obstacle's *velocity obstacle* - here approximated pairwise:
the candidate is rejected if any robot position along the rollout gets
within (robot_radius + obstacle_radius) of the obstacle's
constant-velocity prediction at the matching time.  Surviving
candidates are scored like DWA (heading + speed).

This is the practical "sampling + forward simulation" variant of VO:
it captures the VO guarantee (no collision if all obstacles keep their
velocities) without constructing the constraint cones explicitly.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import numpy as np

from ..localization.coordinate_transform import normalize_angle
from ..localization.pose_estimator import Point2D, Pose, Twist
from ..mapping.occupancy_grid import OccupancyGrid
from .collision_checker import CollisionChecker, Footprint
from .dynamic_window_approach import rollout_unicycle
from .obstacle_tracker import TrackedObstacle


@dataclass
class VOResult:
    linear: float
    angular: float
    score: float = 0.0
    feasible: bool = True
    reason: str = "ok"

    @property
    def command(self) -> Twist:
        return Twist(self.linear, self.angular)


class VelocityObstacle:
    """Velocity selection against moving obstacles.

    ``config`` follows the same duck-typed contract as the DWA's.
    """

    def __init__(self, config=None, time_step: float = 0.15,
                 horizon: float = 2.0):
        if config is None:
            from .obstacle_config import DynamicWindowConfig
            config = DynamicWindowConfig()
        self.config = config
        self.time_step = time_step
        self.horizon = horizon
        self._checker = CollisionChecker(
            Footprint.circular(self.config.robot_radius))

    # ------------------------------------------------------------------ #
    def compute(self, pose: Pose, current: Twist, goal: Point2D,
                tracks: Sequence[TrackedObstacle],
                grid: Optional[OccupancyGrid] = None) -> VOResult:
        cfg = self.config
        tracks = list(tracks)
        if not tracks:
            return VOResult(0.0, 0.0, feasible=False,
                            reason="no tracks to avoid")

        v_lo = max(cfg.min_speed, current.linear - cfg.max_accel * cfg.dt)
        v_hi = min(cfg.max_speed, current.linear + cfg.max_accel * cfg.dt)
        w_lo = max(-cfg.max_yaw_rate,
                   current.angular - cfg.max_yaw_accel * cfg.dt)
        w_hi = min(cfg.max_yaw_rate,
                   current.angular + cfg.max_yaw_accel * cfg.dt)

        steps = max(1, int(round(self.horizon / self.time_step)))
        best: Optional[VOResult] = None
        best_score = -math.inf

        for v in np.linspace(max(0.0, v_lo), v_hi, cfg.speed_samples):
            for w in np.linspace(w_lo, w_hi, cfg.yaw_samples):
                trajectory = rollout_unicycle(pose, float(v), float(w),
                                              self.time_step, steps)
                if grid is not None and any(
                        self._checker.is_pose_colliding(p, grid)
                        for p in trajectory):
                    continue
                if not self._safe_against_tracks(trajectory, tracks):
                    continue
                score = self._score(trajectory, goal, float(v))
                if score > best_score:
                    best_score = score
                    best = VOResult(float(v), float(w), score)

        if best is None:
            # Every sampled velocity collides: brake and steer away.
            return VOResult(0.0, 0.0, feasible=False,
                            reason="all candidate velocities collide")
        return best

    # ------------------------------------------------------------------ #
    def _safe_against_tracks(self, trajectory: List[Pose],
                             tracks: List[TrackedObstacle]) -> bool:
        radius = self.config.robot_radius
        for i, pose in enumerate(trajectory):
            t = i * self.time_step
            for track in tracks:
                future = track.position_at(t)
                if math.hypot(future.x - pose.x, future.y - pose.y) <= \
                        radius + track.radius + 0.02:
                    return False
        return True

    def _score(self, trajectory: List[Pose], goal: Point2D,
               v: float) -> float:
        cfg = self.config
        final = trajectory[-1]
        goal_bearing = math.atan2(goal.y - final.y, goal.x - final.x)
        heading = (math.pi - abs(normalize_angle(goal_bearing
                                                 - final.theta))) / math.pi
        speed = v / max(cfg.max_speed, 1e-6)
        # Prefer candidates that also close distance to the goal.
        start_d = math.hypot(trajectory[0].x - goal.x,
                             trajectory[0].y - goal.y)
        end_d = math.hypot(final.x - goal.x, final.y - goal.y)
        progress = (start_d - end_d) / max(start_d, 1e-6)
        return cfg.weight_heading * heading + cfg.weight_speed * speed + progress
