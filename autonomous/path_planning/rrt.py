"""RRT - rapidly-exploring random tree for continuous 2D spaces.

Grows a space-filling tree from the start toward random samples,
biasing occasionally at the goal; collision checks ray-cast the grid
with Bresenham so paths are continuous, not grid-constrained.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
import random
from typing import List, Optional, Tuple

from ..localization.pose_estimator import Point2D
from ..mapping.occupancy_grid import OccupancyGrid, bresenham_line
from .planner_config import GlobalPlannerConfig, PathResult


class RRTPlanner:
    """Basic RRT with goal bias and grid-based collision checking."""

    def __init__(self, config: Optional[GlobalPlannerConfig] = None,
                 seed: Optional[int] = None):
        self.config = config if config is not None else GlobalPlannerConfig()
        self._rng = random.Random(
            seed if seed is not None else self.config.rrt_seed)

    # ------------------------------------------------------------------ #
    def plan(self, start: Point2D, goal: Point2D,
             grid: OccupancyGrid) -> PathResult:
        cfg = self.config
        if self._cell_blocked(grid, start):
            return PathResult(False, planner="rrt", message="start blocked")
        if self._cell_blocked(grid, goal):
            return PathResult(False, planner="rrt", message="goal blocked")

        x_min = grid.origin.x
        x_max = grid.origin.x + grid.width * grid.resolution
        y_min = grid.origin.y
        y_max = grid.origin.y + grid.height * grid.resolution

        nodes: List[Point2D] = [start]
        parents: List[int] = [-1]

        for iteration in range(cfg.rrt_max_iterations):
            if self._rng.random() < cfg.rrt_goal_bias:
                sample = Point2D(goal.x, goal.y)
            else:
                sample = Point2D(self._rng.uniform(x_min, x_max),
                                 self._rng.uniform(y_min, y_max))

            nearest_idx = self._nearest(nodes, sample)
            new_node = self._steer(nodes[nearest_idx], sample,
                                   cfg.rrt_step_size)
            if self._cell_blocked(grid, new_node) or not self._segment_free(
                    grid, nodes[nearest_idx], new_node):
                continue
            nodes.append(new_node)
            parents.append(nearest_idx)

            if (new_node.distance_to(goal) <= cfg.rrt_goal_tolerance
                    and self._segment_free(grid, new_node, goal)):
                path = self._trace(nodes, parents, len(nodes) - 1)
                path.append(Point2D(goal.x, goal.y))
                return PathResult.from_path(path, "rrt",
                                            nodes_expanded=len(nodes),
                                            message=f"found in {iteration+1} iters")

        return PathResult(False, planner="rrt", nodes_expanded=len(nodes),
                          message="iteration limit reached")

    # ------------------------------------------------------------------ #
    def _nearest(self, nodes: List[Point2D], sample: Point2D) -> int:
        best_idx, best_dist = 0, math.inf
        for idx, node in enumerate(nodes):
            d = node.distance_to(sample)
            if d < best_dist:
                best_idx, best_dist = idx, d
        return best_idx

    def _steer(self, from_point: Point2D, to_point: Point2D,
               max_step: float) -> Point2D:
        dist = from_point.distance_to(to_point)
        if dist <= max_step:
            return Point2D(to_point.x, to_point.y)
        ratio = max_step / dist
        return Point2D(from_point.x + ratio * (to_point.x - from_point.x),
                       from_point.y + ratio * (to_point.y - from_point.y))

    def _cell_blocked(self, grid: OccupancyGrid, point: Point2D) -> bool:
        col, row = grid.world_to_grid(point.x, point.y)
        if not grid.is_in_bounds(col, row):
            return True
        return not grid.is_free(col, row,
                                allow_unknown=self.config.allow_unknown)

    def _segment_free(self, grid: OccupancyGrid, a: Point2D,
                      b: Point2D) -> bool:
        """Bresenham-based line-of-sight test."""
        c0, r0 = grid.world_to_grid(a.x, a.y)
        c1, r1 = grid.world_to_grid(b.x, b.y)
        for col, row in bresenham_line(c0, r0, c1, r1):
            if not grid.is_in_bounds(col, row):
                continue  # off-map cells cannot block an on-map segment
            if not grid.is_free(col, row,
                                allow_unknown=self.config.allow_unknown):
                return False
        return True

    def _trace(self, nodes: List[Point2D], parents: List[int],
               idx: int) -> List[Point2D]:
        path: List[Point2D] = []
        while idx != -1:
            path.append(Point2D(nodes[idx].x, nodes[idx].y))
            idx = parents[idx]
        path.reverse()
        return path
