"""Log-odds occupancy grid with world<->cell conversions."""
from __future__ import annotations

import numpy as np


class OccupancyGrid:
    """2-D occupancy grid storing log-odds per cell.

    Free cells receive ``-log_odds_free``, occupied ``+log_odds_occ``; values
    are clamped to +-``clamp``. Occupancy probability is the logistic of the
    log-odds; a cell counts as occupied above ``occupied_threshold``.
    """

    def __init__(self, width, height, resolution=0.1, origin=(0.0, 0.0),
                 log_odds_occ=0.85, log_odds_free=-0.40, clamp=4.0,
                 occupied_threshold=0.65):
        if width <= 0 or height <= 0 or resolution <= 0:
            raise ValueError("width, height, resolution must be positive")
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin = np.asarray(origin, dtype=float)
        self.log_odds_occ = float(log_odds_occ)
        self.log_odds_free = float(log_odds_free)
        self.clamp = float(clamp)
        self.occupied_threshold = float(occupied_threshold)
        self._log_odds = np.zeros((self.height, self.width))

    def world_to_cell(self, point):
        """World (x, y) -> (row, col) (no bounds check)."""
        point = np.asarray(point, dtype=float)
        col = int(np.floor((point[0] - self.origin[0]) / self.resolution))
        row = int(np.floor((point[1] - self.origin[1]) / self.resolution))
        return (row, col)

    def cell_to_world(self, cell):
        """Cell centre in world coordinates."""
        row, col = cell
        return (self.origin[0] + (col + 0.5) * self.resolution,
                self.origin[1] + (row + 0.5) * self.resolution)

    def in_bounds(self, cell):
        row, col = cell
        return 0 <= row < self.height and 0 <= col < self.width

    def update_cell(self, cell, occupied):
        """Apply one observation hit/miss to a cell."""
        if not self.in_bounds(cell):
            return
        delta = self.log_odds_occ if occupied else self.log_odds_free
        row, col = cell
        self._log_odds[row, col] = float(np.clip(
            self._log_odds[row, col] + delta, -self.clamp, self.clamp))

    def probability(self, cell):
        """Occupancy probability of a cell (0.5 prior outside the grid)."""
        if not self.in_bounds(cell):
            return 0.5
        row, col = cell
        log_odds = self._log_odds[row, col]
        return float(1.0 - 1.0 / (1.0 + np.exp(log_odds)))

    def is_occupied(self, cell):
        return self.probability(cell) > self.occupied_threshold

    def is_free(self, cell):
        return self.probability(cell) < (1.0 - self.occupied_threshold)

    def probability_array(self):
        """Full grid of occupancy probabilities."""
        return 1.0 - 1.0 / (1.0 + np.exp(self._log_odds))

    def occupancy_array(self):
        """Boolean occupied mask."""
        return self.probability_array() > self.occupied_threshold

    def reset(self):
        self._log_odds = np.zeros((self.height, self.width))
