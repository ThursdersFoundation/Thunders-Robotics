"""Path smoothing - gradient relaxation, shortcutting and subdivision.

Three complementary techniques:

* :meth:`PathSmoother.smooth` - iterative gradient relaxation that
  trades off path length (stay near the original) vs. curvature
  (pull toward the midpoint of neighbours), skipping any point whose
  relaxation would enter an obstacle.
* :meth:`PathSmoother.shortcut` - line-of-sight shortcutting that
  collapses collinear/passable runs of points.
* :meth:`PathSmoother.chaikin` - corner-cutting subdivision for
  visualization or fine sampling.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

from ..localization.pose_estimator import Point2D
from ..mapping.occupancy_grid import OccupancyGrid, bresenham_line
from .planner_config import path_length


class PathSmoother:
    """Smoothing utilities applied to waypoint lists."""

    def __init__(self, collision_check: bool = True):
        self.collision_check = collision_check

    # ------------------------------------------------------------------ #
    def smooth(self, path: List[Point2D], grid: Optional[OccupancyGrid],
               weight_data: float = 0.25, weight_smooth: float = 0.35,
               tolerance: float = 1e-3, max_iterations: int = 200
               ) -> List[Point2D]:
        """Gradient relaxation; endpoints are pinned.

        ``weight_data`` anchors points to the original path,
        ``weight_smooth`` pulls them toward their neighbours' midpoint.
        Relaxed points that land in occupied cells are reverted.
        """
        if len(path) <= 2:
            return list(path)
        original = [Point2D(p.x, p.y) for p in path]
        new_path = [Point2D(p.x, p.y) for p in path]

        for _ in range(max_iterations):
            change = 0.0
            for i in range(1, len(new_path) - 1):
                prev_x, prev_y = new_path[i - 1].x, new_path[i - 1].y
                next_x, next_y = new_path[i + 1].x, new_path[i + 1].y
                candidate_x = new_path[i].x + weight_data * \
                    (original[i].x - new_path[i].x) + weight_smooth * \
                    (prev_x + next_x - 2.0 * new_path[i].x)
                candidate_y = new_path[i].y + weight_data * \
                    (original[i].y - new_path[i].y) + weight_smooth * \
                    (prev_y + next_y - 2.0 * new_path[i].y)

                if self.collision_check and grid is not None and \
                        self._cell_blocked(grid, candidate_x, candidate_y):
                    continue  # keep the previous, safe position
                change = max(change,
                             abs(candidate_x - new_path[i].x),
                             abs(candidate_y - new_path[i].y))
                new_path[i] = Point2D(candidate_x, candidate_y)
            if change < tolerance:
                break

        # Never let smoothing *lengthen* the path materially.
        if path_length(new_path) > path_length(original) * 1.10:
            return list(path)
        return new_path

    # ------------------------------------------------------------------ #
    def shortcut(self, path: List[Point2D], grid: Optional[OccupancyGrid]
                 ) -> List[Point2D]:
        """Greedy line-of-sight shortcutting (string pulling)."""
        if len(path) <= 2 or grid is None:
            return list(path)
        result: List[Point2D] = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            # Find the farthest visible waypoint.
            while j > i + 1 and not self._segment_free(grid, path[i], path[j]):
                j -= 1
            result.append(path[j])
            i = j
        return result

    # ------------------------------------------------------------------ #
    @staticmethod
    def chaikin(path: List[Point2D], iterations: int = 1) -> List[Point2D]:
        """Chaikin corner-cutting subdivision (doubles points per pass)."""
        if len(path) < 3 or iterations <= 0:
            return list(path)
        points = list(path)
        for _ in range(iterations):
            result: List[Point2D] = [points[0]]
            for i in range(len(points) - 1):
                a, b = points[i], points[i + 1]
                result.append(Point2D(0.75 * a.x + 0.25 * b.x,
                                      0.75 * a.y + 0.25 * b.y))
                result.append(Point2D(0.25 * a.x + 0.75 * b.x,
                                      0.25 * a.y + 0.75 * b.y))
            result.append(points[-1])
            points = result
        return points

    # ------------------------------------------------------------------ #
    def _cell_blocked(self, grid: OccupancyGrid, x: float, y: float) -> bool:
        col, row = grid.world_to_grid(x, y)
        if not grid.is_in_bounds(col, row):
            return True
        return grid.is_occupied(col, row)

    def _segment_free(self, grid: OccupancyGrid, a: Point2D,
                      b: Point2D) -> bool:
        c0, r0 = grid.world_to_grid(a.x, a.y)
        c1, r1 = grid.world_to_grid(b.x, b.y)
        return all(not grid.is_occupied(c, r) for c, r in
                   bresenham_line(c0, r0, c1, r1) if grid.is_in_bounds(c, r))
