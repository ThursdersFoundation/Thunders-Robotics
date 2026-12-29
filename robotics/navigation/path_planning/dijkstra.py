"""Dijkstra grid search (uniform-cost, no heuristic)."""
from __future__ import annotations

import heapq

import numpy as np

from robotics.navigation.path_planning.a_star import _neighbors


def dijkstra(grid, start, goal, connectivity=8):
    """Shortest grid path; returns (path, total_cost) or (None, inf)."""
    grid = np.asarray(grid)
    start, goal = tuple(start), tuple(goal)
    if grid[start] > 0 or grid[goal] > 0:
        raise ValueError("start and goal must be free cells")
    open_heap = [(0.0, start)]
    dist = {start: 0.0}
    came_from = {}
    while open_heap:
        d, current = heapq.heappop(open_heap)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return path[::-1], d
        if d > dist.get(current, float("inf")):
            continue
        for neighbor, step_cost in _neighbors(current, grid, connectivity):
            nd = d + step_cost
            if nd < dist.get(neighbor, float("inf")):
                dist[neighbor] = nd
                came_from[neighbor] = current
                heapq.heappush(open_heap, (nd, neighbor))
    return None, float("inf")
