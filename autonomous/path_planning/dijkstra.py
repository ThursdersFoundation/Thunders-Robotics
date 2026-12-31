"""Dijkstra's algorithm on occupancy grids.

Uniform-cost search - slower than A* but produces the exact optimal
path, which makes it a useful reference/benchmark and a fallback when
the heuristic could mislead (e.g. grids with soft costs).

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Tuple

from ..localization.pose_estimator import Point2D
from ..mapping.occupancy_grid import OccupancyGrid
from .planner_config import GlobalPlannerConfig, PathResult
from .a_star import nearest_free_cell

_SQRT2 = math.sqrt(2.0)


class DijkstraPlanner:
    """Optimal-cost grid search (8- or 4-connected)."""

    def __init__(self, config: Optional[GlobalPlannerConfig] = None):
        self.config = config if config is not None else GlobalPlannerConfig()

    def plan(self, start: Point2D, goal: Point2D,
             grid: OccupancyGrid) -> PathResult:
        cfg = self.config
        start_cell = grid.world_to_grid(start.x, start.y)
        goal_cell = grid.world_to_grid(goal.x, goal.y)

        for name, cell in (("start", start_cell), ("goal", goal_cell)):
            if not grid.is_in_bounds(*cell):
                return PathResult(False, planner="dijkstra",
                                  message=f"{name} outside map bounds")
            if not self._traversable(grid, cell):
                if name == "start":
                    # Inside an inflated buffer: plan from the nearest
                    # free cell (mirrors the A* behaviour).
                    snapped = nearest_free_cell(
                        grid, start_cell,
                        lambda c: self._traversable(grid, c))
                    if snapped is None:
                        return PathResult(False, planner="dijkstra",
                                          message="start blocked, no free "
                                                  "cell nearby")
                    start_cell = snapped
                    continue
                return PathResult(False, planner="dijkstra",
                                  message=f"{name} cell is blocked")
        if start_cell == goal_cell:
            return PathResult.from_path([start, goal], "dijkstra")

        open_heap: List[Tuple[float, int, Tuple[int, int]]] = []
        counter = 0
        dist: Dict[Tuple[int, int], float] = {start_cell: 0.0}
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        heapq.heappush(open_heap, (0.0, counter, start_cell))
        expanded = 0
        diagonal = cfg.diagonal_moves

        while open_heap:
            d, _, current = heapq.heappop(open_heap)
            if d > dist.get(current, math.inf):
                continue  # stale heap entry
            if current == goal_cell:
                cells = [current]
                while cells[-1] in came_from:
                    cells.append(came_from[cells[-1]])
                cells.reverse()
                points = [Point2D(*grid.grid_to_world(c, r))
                          for c, r in cells]
                points[0], points[-1] = Point2D(start.x, start.y), \
                    Point2D(goal.x, goal.y)
                return PathResult.from_path(points, "dijkstra",
                                            nodes_expanded=expanded)
            expanded += 1
            if expanded > cfg.max_expansions:
                return PathResult(False, planner="dijkstra",
                                  nodes_expanded=expanded,
                                  message="expansion limit exceeded")

            for neighbour, cost in self._neighbours(grid, current, diagonal):
                if not self._traversable(grid, neighbour):
                    continue
                tentative = d + cost
                if tentative < dist.get(neighbour, math.inf):
                    dist[neighbour] = tentative
                    came_from[neighbour] = current
                    counter += 1
                    heapq.heappush(open_heap, (tentative, counter, neighbour))

        return PathResult(False, planner="dijkstra", nodes_expanded=expanded,
                          message="no path found (goal unreachable)")

    def _traversable(self, grid: OccupancyGrid, cell) -> bool:
        col, row = cell
        return grid.is_free(col, row, allow_unknown=self.config.allow_unknown)

    def _neighbours(self, grid: OccupancyGrid, current, diagonal):
        col, row = current
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
        if diagonal:
            moves += [(1, 1, _SQRT2), (1, -1, _SQRT2),
                      (-1, 1, _SQRT2), (-1, -1, _SQRT2)]
        for dc, dr, cost in moves:
            n_col, n_row = col + dc, row + dr
            if diagonal and dc != 0 and dr != 0:
                # Prevent corner cutting like A*.
                if not (self._traversable(grid, (col + dc, row))
                        and self._traversable(grid, (col, row + dr))):
                    continue
            yield (n_col, n_row), cost
