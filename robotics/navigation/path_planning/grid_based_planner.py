"""World<->grid bridge with inflation on top of the grid planners."""
from __future__ import annotations

import numpy as np

from robotics.navigation.path_planning.a_star import a_star
from robotics.navigation.path_planning.dijkstra import dijkstra


class GridPlanner:
    """Plans in world coordinates using an occupancy grid.

    ``grid``: 0 = free, > 0 = occupied; ``origin`` is the world coordinate of
    cell (0, 0); ``resolution`` metres per cell. ``inflate_cells`` thickens
    obstacles by that many cells (binary dilation) so plans keep clearance.
    """

    def __init__(self, grid, origin=(0.0, 0.0), resolution=0.1,
                 inflate_cells=0):
        self.grid = np.asarray(grid)
        if self.grid.ndim != 2:
            raise ValueError("grid must be 2-D")
        self.origin = np.asarray(origin, dtype=float)
        self.resolution = float(resolution)
        if inflate_cells < 0:
            raise ValueError("inflate_cells must be >= 0")
        self._inflated = self._inflate(self.grid, inflate_cells)

    @staticmethod
    def _inflate(grid, cells):
        if cells == 0:
            return grid.copy()
        occupied = grid > 0
        out = occupied.copy()
        current = occupied
        for _ in range(cells):
            grown = current.copy()
            grown[1:, :] |= current[:-1, :]
            grown[:-1, :] |= current[1:, :]
            grown[:, 1:] |= current[:, :-1]
            grown[:, :-1] |= current[:, 1:]
            current = grown
            out |= grown
        return np.where(out, 1, 0)

    def world_to_cell(self, point):
        """World (x, y) -> integer (row, col)."""
        point = np.asarray(point, dtype=float)
        col = int(np.floor((point[0] - self.origin[0]) / self.resolution))
        row = int(np.floor((point[1] - self.origin[1]) / self.resolution))
        if not (0 <= row < self.grid.shape[0] and 0 <= col < self.grid.shape[1]):
            raise ValueError(f"point {point} outside the grid extent")
        return (row, col)

    def cell_to_world(self, cell):
        """Cell centre in world coordinates."""
        row, col = cell
        return (self.origin[0] + (col + 0.5) * self.resolution,
                self.origin[1] + (row + 0.5) * self.resolution)

    def plan(self, start_xy, goal_xy, method="a_star", connectivity=8):
        """Plan in world coordinates; returns an (N, 2) array or None."""
        start_cell = self.world_to_cell(start_xy)
        goal_cell = self.world_to_cell(goal_xy)
        if method == "a_star":
            path = a_star(self._inflated, start_cell, goal_cell, connectivity)
        elif method == "dijkstra":
            path, _ = dijkstra(self._inflated, start_cell, goal_cell,
                               connectivity)
        else:
            raise ValueError(f"unknown planning method '{method}'")
        if path is None:
            return None
        return np.array([self.cell_to_world(c) for c in path])
