"""Dynamic Window Approach (DWA) local obstacle avoidance.

Samples (v, w) pairs inside the *dynamic window* - the set of velocities
reachable within one control period given acceleration limits - rolls
every candidate out simultaneously (vectorized unicycle integration),
discards colliding ones and scores the rest on heading, clearance and
speed (Fox, Burgard & Thrun, 1997).

Map queries use precomputed ``blocked`` / distance fields (see
``collision_checker.build_safety_fields``) cached per grid version, so a
full evaluation costs a handful of numpy operations per rollout step.

When *every* candidate collides, the planner falls back to the
"maximum survival time" candidate instead of freezing (deep first-
collision step), which lets the robot turn away from trouble.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import numpy as np

from ..localization.pose_estimator import Point2D, Pose, Twist
from ..mapping.occupancy_grid import OccupancyGrid
from .collision_checker import build_safety_fields
from .obstacle_tracker import TrackedObstacle


@dataclass
class DWAResult:
    linear: float
    angular: float
    trajectory: List[Pose] = field(default_factory=list)
    score: float = 0.0
    feasible: bool = True
    reason: str = "ok"

    @property
    def command(self) -> Twist:
        return Twist(self.linear, self.angular)


def rollout_unicycle(pose: Pose, v: float, w: float, dt: float,
                     steps: int) -> List[Pose]:
    """Forward-simulate the unicycle model (kept local so this package
    does not depend on ``path_planning``; mirrors its trajectory
    generator)."""
    poses = [Pose(pose.x, pose.y, pose.theta)]
    x, y, th = pose.x, pose.y, pose.theta
    for _ in range(steps):
        if abs(w) < 1e-9:
            x += v * dt * math.cos(th)
            y += v * dt * math.sin(th)
        else:
            x += (v / w) * (math.sin(th + w * dt) - math.sin(th))
            y -= (v / w) * (math.cos(th + w * dt) - math.cos(th))
            th = (th + w * dt + math.pi) % (2.0 * math.pi) - math.pi
        poses.append(Pose(x, y, th))
    return poses


class DynamicWindowApproach:
    """Classic DWA velocity selector (vectorized).

    ``config`` may be any object exposing the DWA parameters
    (``max_speed``, ``max_yaw_rate``, ``robot_radius``, ...) - both
    :class:`DynamicWindowConfig` here and the path-planning stack's
    ``LocalPlannerConfig`` satisfy this.
    """

    def __init__(self, config=None):
        if config is None:
            from .obstacle_config import DynamicWindowConfig
            config = DynamicWindowConfig()
        self.config = config
        self._field_cache = None  # (fingerprint, blocked, distance)

    # ------------------------------------------------------------------ #
    def compute(self, pose: Pose, current: Twist, goal: Point2D,
                grid: Optional[OccupancyGrid] = None,
                tracks: Optional[Sequence[TrackedObstacle]] = None
                ) -> DWAResult:
        cfg = self.config
        tracks = list(tracks or [])

        v_lo, v_hi = self._window_linear(current.linear)
        w_lo, w_hi = self._window_angular(current.angular)
        vs = np.linspace(v_lo, v_hi, cfg.speed_samples)
        ws = np.linspace(w_lo, w_hi, cfg.yaw_samples)
        V, W = np.meshgrid(vs, ws, indexing="ij")
        V, W = V.ravel(), W.ravel()
        K = V.size
        steps = max(1, int(round(cfg.horizon / cfg.dt)))
        dt = cfg.dt

        # Candidate state and bookkeeping.
        x = np.full(K, pose.x)
        y = np.full(K, pose.y)
        th = np.full(K, pose.theta)
        collided = np.zeros(K, dtype=bool)
        first_collision = np.full(K, steps + 1, dtype=int)
        min_clearance = np.full(K, np.inf)

        straight = np.abs(W) < 1e-9
        W_safe = np.where(straight, 1.0, W)

        # Grid fields (cached per map version).
        fields = self._safety_fields(grid) if grid is not None else None
        if fields is not None:
            blocked_f, dist_f = fields

        # Track geometry: (x, y, vx, vy, radius) rows.
        if tracks:
            track_arr = np.array([[t.position.x, t.position.y,
                                   t.velocity.x, t.velocity.y, t.radius]
                                  for t in tracks])

        # --- Collision at the start pose (step 0) ---------------------- #
        hit0 = np.zeros(K, dtype=bool)
        if fields is not None:
            col0, row0 = self._to_cells(pose.x, pose.y, grid)
            hit0[:] = self._lookup(blocked_f, grid, col0, row0)
        if tracks:
            hit0 |= self._tracks_hit(pose.x, pose.y, 0.0, track_arr,
                                     cfg.robot_radius)
        first_collision[hit0] = 0
        collided |= hit0

        # --- Rollouts --------------------------------------------------- #
        for i in range(1, steps + 1):
            t_i = i * dt
            x = np.where(straight,
                         x + V * dt * np.cos(th),
                         x + (V / W_safe) * (np.sin(th + W * dt)
                                             - np.sin(th)))
            y = np.where(straight,
                         y + V * dt * np.sin(th),
                         y - (V / W_safe) * (np.cos(th + W * dt)
                                             - np.cos(th)))
            th = th + W * dt

            hit = np.zeros(K, dtype=bool)
            if fields is not None:
                cols = np.floor((x - grid.origin.x)
                                / grid.resolution).astype(np.int64)
                rows = np.floor((y - grid.origin.y)
                                / grid.resolution).astype(np.int64)
                in_bounds = (cols >= 0) & (cols < grid.width) & \
                            (rows >= 0) & (rows < grid.height)
                hit |= ~in_bounds  # leaving the map counts as unsafe
                inside = np.nonzero(in_bounds)[0]
                if inside.size:
                    hit[inside] |= blocked_f[rows[inside], cols[inside]]
                # Clearance for the still-feasible candidates.
                alive = np.nonzero(~collided)[0]
                if alive.size:
                    ok = alive[in_bounds[alive]]
                    if ok.size:
                        d = dist_f[rows[ok], cols[ok]] * grid.resolution \
                            - cfg.robot_radius
                        min_clearance[ok] = np.minimum(
                            min_clearance[ok], np.maximum(d, 0.0))
            if tracks:
                d_min = self._tracks_clearance(x, y, t_i, track_arr,
                                               cfg.robot_radius)
                hit |= (d_min <= 0.0)
                alive_mask = ~collided
                if alive_mask.any():
                    min_clearance[alive_mask] = np.minimum(
                        min_clearance[alive_mask],
                        np.maximum(d_min[alive_mask], 0.0))

            newly = hit & ~collided
            first_collision[newly] = i
            collided |= hit
            if collided.all():
                break

        # --- Scoring ---------------------------------------------------- #
        bearing = np.arctan2(goal.y - y, goal.x - x)
        wrapped = np.mod(bearing - th + math.pi, 2.0 * math.pi) - math.pi
        heading = math.pi - np.abs(wrapped)
        clearance = np.clip(np.minimum(min_clearance, cfg.clearance_cap),
                            0.0, cfg.clearance_cap) / cfg.clearance_cap
        speed = np.clip(V / max(cfg.max_speed, 1e-6), 0.0, 1.0)
        # Progress: candidates that actually close distance to the goal
        # beat candidates that merely point at it (without this term a
        # slow candidate always wins near obstacles: same heading, more
        # clearance).
        start_dist = math.hypot(goal.x - pose.x, goal.y - pose.y)
        end_dist = np.hypot(goal.x - x, goal.y - y)
        horizon_distance = max(cfg.max_speed * cfg.horizon, 1e-6)
        progress = np.clip((start_dist - end_dist) / horizon_distance,
                           0.0, 1.0)
        score = (cfg.weight_heading * heading / math.pi
                 + cfg.weight_clearance * clearance
                 + cfg.weight_speed * speed
                 + getattr(cfg, "weight_progress", 0.8) * progress)
        score[collided] = -math.inf

        if np.any(~collided):
            k = int(np.argmax(score))
            return DWAResult(
                float(V[k]), float(W[k]),
                rollout_unicycle(pose, float(V[k]), float(W[k]), dt, steps),
                float(score[k]))
        # Nothing feasible: maximize survival time (deepest collision).
        k = int(np.argmax(first_collision))
        return DWAResult(
            float(V[k]), float(W[k]),
            rollout_unicycle(pose, float(V[k]), float(W[k]), dt, steps),
            -math.inf, feasible=False,
            reason="collision imminent - extending survival time")

    # ------------------------------------------------------------------ #
    # Dynamic window
    # ------------------------------------------------------------------ #
    def _window_linear(self, current_v: float):
        cfg = self.config
        lo = max(cfg.min_speed, current_v - cfg.max_accel * cfg.dt)
        hi = min(cfg.max_speed, current_v + cfg.max_accel * cfg.dt)
        return lo, hi

    def _window_angular(self, current_w: float):
        cfg = self.config
        lo = max(-cfg.max_yaw_rate, current_w - cfg.max_yaw_accel * cfg.dt)
        hi = min(cfg.max_yaw_rate, current_w + cfg.max_yaw_accel * cfg.dt)
        return lo, hi

    # ------------------------------------------------------------------ #
    # Helpers
    # ------------------------------------------------------------------ #
    def _safety_fields(self, grid: OccupancyGrid):
        fingerprint = (id(grid), grid.version, int(grid.data.sum()))
        if self._field_cache is not None and \
                self._field_cache[0] == fingerprint:
            return self._field_cache[1], self._field_cache[2]
        blocked, dist = build_safety_fields(grid,
                                            self.config.robot_radius)
        self._field_cache = (fingerprint, blocked, dist)
        return blocked, dist

    @staticmethod
    def _to_cells(x: float, y: float, grid: OccupancyGrid):
        return (np.int64(math.floor((x - grid.origin.x)
                                    / grid.resolution)),
                np.int64(math.floor((y - grid.origin.y)
                                    / grid.resolution)))

    @staticmethod
    def _lookup(blocked_f, grid: OccupancyGrid, col, row) -> bool:
        if 0 <= col < grid.width and 0 <= row < grid.height:
            return bool(blocked_f[row, col])
        return True  # off-map is unsafe

    @staticmethod
    def _tracks_hit(x: float, y: float, t: float, track_arr: np.ndarray,
                    robot_radius: float) -> bool:
        px = track_arr[:, 0] + track_arr[:, 2] * t
        py = track_arr[:, 1] + track_arr[:, 3] * t
        r = robot_radius + track_arr[:, 4]
        return bool(np.any((px - x) ** 2 + (py - y) ** 2 <= r * r))

    @staticmethod
    def _tracks_clearance(x: np.ndarray, y: np.ndarray, t: float,
                          track_arr: np.ndarray, robot_radius: float
                          ) -> np.ndarray:
        """Per-candidate minimum surface distance to any track (<=0 hit)."""
        px = track_arr[:, 0][None, :] + track_arr[:, 2][None, :] * t
        py = track_arr[:, 1][None, :] + track_arr[:, 3][None, :] * t
        d = np.sqrt((x[:, None] - px) ** 2 + (y[:, None] - py) ** 2) \
            - (robot_radius + track_arr[:, 4][None, :])
        return d.min(axis=1)
