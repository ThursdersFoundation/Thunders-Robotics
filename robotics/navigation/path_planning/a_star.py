"""A* search on occupancy grids (4- or 8-connected, no corner cutting)."""
from __future__ import annotations

import heapq

import numpy as np

_SQRT2 = 1.4142135623730951


def _neighbors(cell, grid, connectivity):
    r, c = cell
    h, w = grid.shape
    out = []
    steps4 = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
    steps_diag = [(1, 1, _SQRT2), (1, -1, _SQRT2), (-1, 1, _SQRT2),
                  (-1, -1, _SQRT2)]
    for dr, dc, cost in steps4 + (steps_diag if connectivity == 8 else []):
        nr, nc = r + dr, c + dc
        if not (0 <= nr < h and 0 <= nc < w):
            continue
        if grid[nr, nc] > 0:
            continue
        if dr != 0 and dc != 0:
            # forbid cutting through occupied corners
            if grid[r + dr, c] > 0 or grid[r, c + dc] > 0:
                continue
        out.append(((nr, nc), cost))
    return out


def _heuristic(cell, goal, connectivity):
    dr, dc = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
    if connectivity == 4:
        return float(dr + dc)
    return float(max(dr, dc) + (_SQRT2 - 1.0) * min(dr, dc))  # octile


def a_star(grid, start, goal, connectivity=8):
    """Optimal grid path from start to goal.

    ``grid``: 2-D array, 0 = free, > 0 = occupied; ``start``/``goal`` are
    (row, col). Returns the list of cells including both endpoints, or None
    when unreachable. Raises ValueError on occupied endpoints.
    """
    grid = np.asarray(grid)
    start, goal = tuple(start), tuple(goal)
    for name, cell in (("start", start), ("goal", goal)):
        if not (0 <= cell[0] < grid.shape[0] and 0 <= cell[1] < grid.shape[1]):
            raise ValueError(f"{name} {cell} outside the grid")
        if grid[cell] > 0:
            raise ValueError(f"{name} cell {cell} is occupied")
    open_heap = [(0.0, 0.0, start)]
    g_cost = {start: 0.0}
    came_from = {}
    closed = set()
    while open_heap:
        _, g, current = heapq.heappop(open_heap)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return path[::-1]
        if current in closed:
            continue
        closed.add(current)
        for neighbor, step_cost in _neighbors(current, grid, connectivity):
            tentative = g + step_cost
            if tentative < g_cost.get(neighbor, float("inf")):
                g_cost[neighbor] = tentative
                came_from[neighbor] = current
                f = tentative + _heuristic(neighbor, goal, connectivity)
                heapq.heappush(open_heap, (f, tentative, neighbor))
    return None
