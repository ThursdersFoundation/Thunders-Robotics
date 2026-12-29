"""Velocity Obstacle (VO) navigation among moving obstacles."""
from __future__ import annotations

import numpy as np


class VelocityObstacleNavigator:
    """Sample-based VO selection for a differential/omni base.

    For each candidate velocity the navigator checks whether the relative
    motion brings the robot inside any obstacle's inflated disc within the
    horizon; among safe candidates it picks the one best aligned with the
    goal direction.
    """

    def __init__(self, max_speed=1.0, robot_radius=0.2, horizon=2.0,
                 n_samples_v=15, n_samples_ang=31):
        if max_speed <= 0:
            raise ValueError("max_speed must be positive")
        self.max_speed = float(max_speed)
        self.robot_radius = float(robot_radius)
        self.horizon = float(horizon)
        self.n_samples_v = int(n_samples_v)
        self.n_samples_ang = int(n_samples_ang)

    def collides_within_horizon(self, velocity, rel_position,
                                obstacle_velocity):
        """True if pursuing ``velocity`` hits the obstacle within horizon."""
        rel_position = np.asarray(rel_position, dtype=float)
        v_rel = np.asarray(velocity, dtype=float) - np.asarray(
            obstacle_velocity, dtype=float)
        speed2 = v_rel @ v_rel
        if speed2 < 1e-12:
            return bool(np.linalg.norm(rel_position) < self.robot_radius)
        t = float(np.clip((rel_position @ v_rel) / speed2, 0.0, self.horizon))
        closest = rel_position - v_rel * t
        return bool(np.linalg.norm(closest) < self.robot_radius)

    def select_velocity(self, robot_pos, goal_pos, obstacles, rng=None,
                        seed=None):
        """Pick the best (vx, vy) from the sampled disc.

        ``obstacles``: iterable of (position, velocity) pairs. Returns a 2-vector.
        """
        rng = rng if rng is not None else np.random.default_rng(seed)
        goal_dir = np.asarray(goal_pos, dtype=float) - np.asarray(
            robot_pos, dtype=float)
        goal_dist = np.linalg.norm(goal_dir)
        goal_dir = goal_dir / goal_dist if goal_dist > 1e-9 else np.array([1.0, 0.0])
        best = None
        for speed in np.linspace(0.0, self.max_speed, self.n_samples_v):
            for ang in np.linspace(0.0, 2.0 * np.pi, self.n_samples_ang,
                                   endpoint=False):
                v = speed * np.array([np.cos(ang), np.sin(ang)])
                unsafe = False
                for pos, vel in obstacles:
                    rel = np.asarray(pos, dtype=float) - np.asarray(
                        robot_pos, dtype=float)
                    if self.collides_within_horizon(v, rel, vel):
                        unsafe = True
                        break
                if unsafe:
                    continue
                # score: prefer goal-aligned, higher speed
                alignment = float(v @ goal_dir) / self.max_speed
                score = alignment + 0.3 * speed / self.max_speed
                if best is None or score > best[0]:
                    best = (score, v)
        if best is None:
            return np.zeros(2)      # full stop: all samples unsafe
        return best[1]
