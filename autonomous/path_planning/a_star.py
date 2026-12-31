"""A* search on occupancy grids.

8-connected (or 4-connected) search with the octile-distance heuristic
and corner-cutting prevention, so paths never squeeze diagonally past an
occupied cell.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Tuple

from ..localization.pose_estimator import Point2D
from ..mapping.occupancy_grid import OccupancyGrid
from .planner_config import GlobalPlannerConfig, PathResult

_SQRT2 = math.sqrt(2.0)


def nearest_free_cell(grid: OccupancyGrid, cell: Tuple[int, int],
                      is_free, max_radius: int = 15) -> Optional[Tuple[int, int]]:
    """BFS to the closest traversable cell (used when the robot starts
    inside an inflated obstacle buffer).

    ``is_free`` is a callable ``(col, row) -> bool`` carrying the
    planner's traversability rules.  Returns ``None`` when no free cell
    exists within ``max_radius`` cells.
    """
    from collections import deque
    start = (int(cell[0]), int(cell[1]))
    if is_free(start):
        return start
    visited = {start}
    queue = deque([start])
    while queue:
        col, row = queue.popleft()
        if abs(col - start[0]) > max_radius or abs(row - start[1]) > max_radius:
            continue
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            neighbour = (col + dc, row + dr)
            if neighbour in visited or not grid.is_in_bounds(*neighbour):
                continue
            if is_free(neighbour):
                return neighbour
            visited.add(neighbour)
            queue.append(neighbour)
    return None


def octile_distance(a: Tuple[int, int], b: Tuple[int, int]) -> float:
    """Admissible heuristic for 8-connected grids."""
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (_SQRT2 - 2.0) * min(dx, dy)


class AStarPlanner:
    """A* over :class:`OccupancyGrid` cells."""

    def __init__(self, config: Optional[GlobalPlannerConfig] = None):
        self.config = config if config is not None else GlobalPlannerConfig()

    def plan(self, start: Point2D, goal: Point2D,
             grid: OccupancyGrid) -> PathResult:
        cfg = self.config
        start_cell = grid.world_to_grid(start.x, start.y)
        goal_cell = grid.world_to_grid(goal.x, goal.y)

        if not grid.is_in_bounds(*start_cell):
            return PathResult(False, planner="astar",
                              message=f"start {start} outside map bounds")
        if not grid.is_in_bounds(*goal_cell):
            return PathResult(False, planner="astar",
                              message=f"goal {goal} outside map bounds")
        if not self._traversable(grid, goal_cell):
            return PathResult(False, planner="astar",
                              message="goal cell is blocked")
        if not self._traversable(grid, start_cell):
            # Robot is inside an inflated obstacle buffer: plan from the
            # nearest free cell instead of giving up.
            snapped = nearest_free_cell(
                grid, start_cell, lambda cell: self._traversable(grid, cell))
            if snapped is None:
                return PathResult(False, planner="astar",
                                  message="start blocked, no free cell nearby")
            start_cell = snapped
        if start_cell == goal_cell:
            return PathResult.from_path([start, goal], "astar",
                                         message="start == goal")

        diagonal = cfg.diagonal_moves
        open_heap: List[Tuple[float, int, Tuple[int, int]]] = []
        counter = 0
        g_score: Dict[Tuple[int, int], float] = {start_cell: 0.0}
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        closed = set()

        heapq.heappush(open_heap,
                       (octile_distance(start_cell, goal_cell), counter,
                        start_cell))
        expanded = 0

        while open_heap:
            _, _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            if current == goal_cell:
                return PathResult.from_path(
                    self._rebuild_path(grid, came_from, current,
                                       start, goal),
                    "astar", nodes_expanded=expanded)
            closed.add(current)
            expanded += 1
            if expanded > cfg.max_expansions:
                return PathResult(False, planner="astar",
                                  nodes_expanded=expanded,
                                  message="expansion limit exceeded")

            for neighbour, cost in self._neighbours(grid, current, diagonal):
                if neighbour in closed or not self._traversable(grid, neighbour):
                    continue
                tentative = g_score[current] + cost
                if tentative < g_score.get(neighbour, math.inf):
                    g_score[neighbour] = tentative
                    came_from[neighbour] = current
                    counter += 1
                    f = tentative + octile_distance(neighbour, goal_cell)
                    heapq.heappush(open_heap, (f, counter, neighbour))

        return PathResult(False, planner="astar", nodes_expanded=expanded,
                          message="no path found (goal unreachable)")

    # ------------------------------------------------------------------ #
    def _traversable(self, grid: OccupancyGrid, cell) -> bool:
        col, row = cell
        return grid.is_free(col, row, allow_unknown=self.config.allow_unknown)

    def _neighbours(self, grid: OccupancyGrid, current, diagonal):
        col, row = current
        orthogonal = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
        for dc, dr, cost in orthogonal:
            yield (col + dc, row + dr), cost
        if not diagonal:
            return
        for dc, dr, cost in [(1, 1, _SQRT2), (1, -1, _SQRT2),
                             (-1, 1, _SQRT2), (-1, -1, _SQRT2)]:
            n_col, n_row = col + dc, row + dr
            # No corner cutting: both adjacent orthogonal cells must be free.
            if (self._traversable(grid, (col + dc, row))
                    and self._traversable(grid, (col, row + dr))):
                yield (n_col, n_row), cost

    def _rebuild_path(self, grid, came_from, goal_cell, start, goal
                      ) -> List[Point2D]:
        cells = [goal_cell]
        while cells[-1] in came_from:
            cells.append(came_from[cells[-1]])
        cells.reverse()
        points = [Point2D(*grid.grid_to_world(c, r)) for c, r in cells]
        # Snap the ends to the exact requested start/goal coordinates.
        if points:
            points[0] = Point2D(start.x, start.y)
            points[-1] = Point2D(goal.x, goal.y)
        return points
