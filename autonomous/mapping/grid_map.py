"""Log-odds grid map - the mutable working map used by SLAM/mapping.

Unlike :class:`~autonomous.mapping.occupancy_grid.OccupancyGrid` (which
stores ROS-style discrete values), this map keeps per-cell log-odds so
evidence can be added and removed incrementally and probabilities can be
read continuously.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Pose
from .occupancy_grid import OccupancyGrid


def probability_to_log_odds(p: float) -> float:
    p = min(max(p, 1e-6), 1.0 - 1e-6)
    return math.log(p / (1.0 - p))


def log_odds_to_probability(l: float) -> float:
    return 1.0 / (1.0 + math.exp(-l))


class GridMap:
    """Log-odds occupancy map with clamped evidence updates."""

    def __init__(self, resolution: float, width: int, height: int,
                 origin: Optional[Pose] = None,
                 p_hit: float = 0.7, p_miss: float = 0.4,
                 log_odds_cap: float = 5.0):
        if not 0.5 < p_hit < 1.0 or not 0.0 < p_miss < 0.5:
            raise ValueError("p_hit must be > 0.5 and p_miss < 0.5")
        self.resolution = float(resolution)
        self.width, self.height = int(width), int(height)
        self.origin = origin if origin is not None else Pose()
        self.log_odds = np.zeros((self.height, self.width))
        self.l_hit = probability_to_log_odds(p_hit)
        self.l_miss = probability_to_log_odds(p_miss)
        self.log_odds_cap = float(log_odds_cap)

    # ------------------------------------------------------------------ #
    # Frame conversions
    # ------------------------------------------------------------------ #
    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        col = math.floor((x - self.origin.x) / self.resolution)
        row = math.floor((y - self.origin.y) / self.resolution)
        return col, row

    def grid_to_world(self, col: int, row: int) -> Tuple[float, float]:
        return (self.origin.x + (col + 0.5) * self.resolution,
                self.origin.y + (row + 0.5) * self.resolution)

    def in_bounds(self, col: int, row: int) -> bool:
        return 0 <= col < self.width and 0 <= row < self.height

    # ------------------------------------------------------------------ #
    # Evidence updates
    # ------------------------------------------------------------------ #
    def update_hit(self, col: int, row: int) -> None:
        if self.in_bounds(col, row):
            self.log_odds[row, col] = min(
                self.log_odds[row, col] + self.l_hit, self.log_odds_cap)

    def update_miss(self, col: int, row: int) -> None:
        if self.in_bounds(col, row):
            self.log_odds[row, col] = max(
                self.log_odds[row, col] + self.l_miss, -self.log_odds_cap)

    def update_cells(self, cols, rows, hit: bool) -> None:
        """Vectorized update of many cells at once.

        Duplicate indices ACCUMULATE (one update per occurrence) - a
        cell crossed by five beams receives five miss updates, exactly
        like the per-beam code path.  (Plain fancy assignment would
        silently apply only one.)
        """
        cols = np.asarray(cols, dtype=int)
        rows = np.asarray(rows, dtype=int)
        valid = (cols >= 0) & (cols < self.width) & \
                (rows >= 0) & (rows < self.height)
        cols, rows = cols[valid], rows[valid]
        if cols.size == 0:
            return
        delta = self.l_hit if hit else self.l_miss
        np.add.at(self.log_odds, (rows, cols), delta)
        np.clip(self.log_odds, -self.log_odds_cap, self.log_odds_cap,
                out=self.log_odds)

    def decay(self, factor: float = 0.98) -> None:
        """Pull all log-odds toward 0 (unknown) - old evidence fades."""
        if not 0.0 < factor < 1.0:
            raise ValueError("factor must be in (0, 1)")
        self.log_odds *= factor

    # ------------------------------------------------------------------ #
    # Queries
    # ------------------------------------------------------------------ #
    def probability(self, col: int, row: int) -> float:
        if not self.in_bounds(col, row):
            return 0.5
        return log_odds_to_probability(float(self.log_odds[row, col]))

    def probability_array(self) -> np.ndarray:
        """Element-wise probability (vectorized sigmoid)."""
        return 1.0 / (1.0 + np.exp(-self.log_odds))

    def occupancy_score(self, col: int, row: int) -> float:
        """Score in [0, 1]: 0 = unknown/free evidence, 1 = strongly occupied."""
        return max(0.0, 2.0 * (self.probability(col, row) - 0.5))

    def is_occupied(self, col: int, row: int,
                    threshold: float = 0.65) -> bool:
        return self.probability(col, row) >= threshold

    def is_free(self, col: int, row: int, threshold: float = 0.35) -> bool:
        return self.probability(col, row) <= threshold

    def get_occupied_cells(self, threshold: float = 0.65
                           ) -> np.ndarray:
        """(N, 2) array of [col, row] cells above the occupancy threshold."""
        prob = self.probability_array()
        rows, cols = np.nonzero(prob >= threshold)
        return np.column_stack([cols, rows])

    # ------------------------------------------------------------------ #
    # Conversion
    # ------------------------------------------------------------------ #
    def to_occupancy_grid(self, free_threshold: float = 0.35,
                          occupied_threshold: float = 0.65) -> OccupancyGrid:
        """Convert to a discrete ROS-style grid for the planners."""
        prob = self.probability_array()
        data = np.full(prob.shape, -1, dtype=np.int16)
        data[prob <= free_threshold] = 0
        data[prob >= occupied_threshold] = 100
        return OccupancyGrid(self.resolution, self.width, self.height,
                             Pose(self.origin.x, self.origin.y,
                                  self.origin.theta), data)

    @classmethod
    def from_occupancy_grid(cls, grid: OccupancyGrid, p_hit: float = 0.9,
                            p_miss: float = 0.1) -> "GridMap":
        grid_map = cls(grid.resolution, grid.width, grid.height,
                       Pose(grid.origin.x, grid.origin.y, grid.origin.theta),
                       p_hit=p_hit, p_miss=p_miss)
        grid_map.log_odds = np.where(
            grid.data == 100, probability_to_log_odds(p_hit),
            np.where(grid.data == 0, probability_to_log_odds(p_miss), 0.0))
        return grid_map
