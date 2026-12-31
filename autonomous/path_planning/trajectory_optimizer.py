"""Trajectory optimizer - elastic-band-style refinement.

Pushes an existing trajectory away from obstacles while keeping it
short and smooth.  Objective per interior point::

    J(p_i) = w_obstacle * clearance_penalty(p_i)
           + w_smooth   * |p_i - midpoint(p_{i-1}, p_{i+1})|^2
           + w_length   * |p_i - original_i|^2

optimized by simple gradient descent with pinned endpoints.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

from ..localization.pose_estimator import Point2D
from ..mapping.occupancy_grid import OccupancyGrid


@dataclass
class OptimizerSettings:
    iterations: int = 60
    learning_rate: float = 0.10
    safety_distance: float = 0.30   # metres of desired clearance
    max_push: float = 0.05          # per-iteration displacement clamp (m)
    weight_obstacle: float = 2.0
    weight_smooth: float = 0.5
    weight_length: float = 0.1


class TrajectoryOptimizer:
    """Refines trajectories for clearance and smoothness."""

    def __init__(self, settings: Optional[OptimizerSettings] = None):
        self.settings = settings if settings is not None else OptimizerSettings()

    def optimize(self, path: List[Point2D],
                 grid: Optional[OccupancyGrid] = None
                 ) -> List[Point2D]:
        """Return a refined copy of ``path`` (endpoints preserved)."""
        if len(path) <= 2:
            return list(path)
        pts = np.array([[p.x, p.y] for p in path], dtype=float)
        original = pts.copy()
        s = self.settings

        for _ in range(s.iterations):
            if pts.shape[0] <= 2:
                break
            gradient = np.zeros_like(pts)

            # Smoothness: pull toward the neighbours' midpoint.
            if pts.shape[0] > 2:
                midpoints = 0.5 * (pts[:-2] + pts[2:])
                smooth_grad = pts[1:-1] - midpoints
                gradient[1:-1] += s.weight_smooth * smooth_grad

            # Length: stay near the original (also regularizes descent).
            gradient += s.weight_length * (pts - original)

            # Obstacle repulsion from nearby occupied cells.
            # _repulsion returns the DESCENT direction (away from the
            # cell), so it enters the gradient with a minus sign and
            # the update ``pts -= lr * gradient`` then moves away.
            if grid is not None:
                for i in range(1, pts.shape[0] - 1):
                    push = self._repulsion(grid, pts[i], s.safety_distance)
                    gradient[i] -= s.weight_obstacle * push

            # Descent step with clamped displacement.
            step = s.learning_rate * gradient
            norms = np.linalg.norm(step, axis=1, keepdims=True)
            scale = np.minimum(1.0, s.max_push / np.maximum(norms, 1e-9))
            pts = pts - step * scale

            # Never step INTO an occupied cell - but points that START
            # inside one (paths through unmapped clutter) must be free
            # to escape, so only revert when the original was safe.
            if grid is not None:
                for i in range(1, pts.shape[0] - 1):
                    col, row = grid.world_to_grid(pts[i, 0], pts[i, 1])
                    if grid.is_in_bounds(col, row) and \
                            grid.is_occupied(col, row):
                        ocol, orow = grid.world_to_grid(original[i, 0],
                                                        original[i, 1])
                        if grid.is_in_bounds(ocol, orow) and \
                                not grid.is_occupied(ocol, orow):
                            pts[i] = original[i]

        return [Point2D(float(x), float(y)) for x, y in pts]

    # ------------------------------------------------------------------ #
    def _repulsion(self, grid: OccupancyGrid, point: np.ndarray,
                   safety_distance: float) -> np.ndarray:
        """Outward push when clearance is below the safety distance."""
        col, row = grid.world_to_grid(point[0], point[1])
        reach = int(math.ceil(safety_distance / grid.resolution)) + 1
        best = None  # nearest occupied cell
        best_dist = math.inf
        for r in range(max(0, row - reach),
                       min(grid.height, row + reach + 1)):
            for c in range(max(0, col - reach),
                           min(grid.width, col + reach + 1)):
                if not grid.is_occupied(c, r):
                    continue
                wx, wy = grid.grid_to_world(c, r)
                d = math.hypot(wx - point[0], wy - point[1])
                if d < best_dist:
                    best_dist = d
                    best = np.array([wx - point[0], wy - point[1]])
        if best is None or best_dist >= safety_distance or best_dist < 1e-6:
            return np.zeros(2)
        # Magnitude grows quadratically as clearance shrinks below safe.
        # Direction: AWAY from the cell (descent direction).
        deficit = (safety_distance - best_dist) / safety_distance
        escape = np.array([point[0] - best[0], point[1] - best[1]])
        return deficit * escape / best_dist
