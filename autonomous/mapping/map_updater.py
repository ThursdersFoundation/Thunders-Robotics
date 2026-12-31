"""Incremental map updates on top of a log-odds :class:`GridMap`.

Wraps the low-level log-odds primitives in map-maintenance operations:
marking/clearing regions, merging maps and time-based forgetting so
stale obstacles eventually disappear.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Iterable, Tuple

import numpy as np

from .grid_map import GridMap
from ..localization.pose_estimator import Pose


class MapUpdater:
    """High-level maintenance operations for a working grid map."""

    def __init__(self, grid_map: GridMap, forgetting_factor: float = 1.0):
        """
        ``forgetting_factor`` < 1 makes evidence decay every call to
        :meth:`decay` (e.g. 0.98 fades old obstacle evidence).
        """
        self.map = grid_map
        self.forgetting_factor = float(forgetting_factor)
        self.updates_applied = 0

    # ------------------------------------------------------------------ #
    # Evidence
    # ------------------------------------------------------------------ #
    def mark_circle(self, x: float, y: float, radius: float) -> None:
        """Mark all cells within ``radius`` metres of a world point as hits."""
        self._apply_circle(x, y, radius, hit=True)

    def clear_circle(self, x: float, y: float, radius: float) -> None:
        """Clear all cells within ``radius`` metres of a world point."""
        self._apply_circle(x, y, radius, hit=False)

    def _apply_circle(self, x: float, y: float, radius: float, hit: bool
                      ) -> None:
        col0, row0 = self.map.world_to_grid(x - radius, y - radius)
        col1, row1 = self.map.world_to_grid(x + radius, y + radius)
        for row in range(max(0, row0), min(self.map.height, row1 + 1)):
            for col in range(max(0, col0), min(self.map.width, col1 + 1)):
                wx, wy = self.map.grid_to_world(col, row)
                if math.hypot(wx - x, wy - y) <= radius:
                    if hit:
                        self.map.update_hit(col, row)
                    else:
                        self.map.update_miss(col, row)
        self.updates_applied += 1

    def mark_polygon(self, world_points: Iterable[Tuple[float, float]]) -> None:
        """Mark the bounding polygon's rasterized interior as occupied.

        Uses even-odd point-in-polygon against the bbox cells; adequate
        for static fixtures (game elements, walls).
        """
        pts = [(float(px), float(py)) for px, py in world_points]
        if len(pts) < 3:
            raise ValueError("need at least 3 polygon vertices")
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        col0, row0 = self.map.world_to_grid(min(xs), min(ys))
        col1, row1 = self.map.world_to_grid(max(xs), max(ys))
        cols, rows = [], []
        for row in range(max(0, row0), min(self.map.height, row1 + 1)):
            for col in range(max(0, col0), min(self.map.width, col1 + 1)):
                wx, wy = self.map.grid_to_world(col, row)
                if _point_in_polygon(wx, wy, pts):
                    cols.append(col)
                    rows.append(row)
        self.map.update_cells(cols, rows, hit=True)
        self.updates_applied += 1

    # ------------------------------------------------------------------ #
    # Time and merging
    # ------------------------------------------------------------------ #
    def decay(self, factor: float = 0.0) -> None:
        """Fade evidence toward unknown; defaults to the configured factor."""
        self.map.decay(factor if factor > 0.0 else self.forgetting_factor)
        self.updates_applied += 1

    def merge(self, other: GridMap) -> None:
        """Log-odds union with another map (independent evidence adds up).

        The two maps must share resolution and origin; cells are paired
        by index.
        """
        if (other.width != self.map.width
                or other.height != self.map.height
                or abs(other.resolution - self.map.resolution) > 1e-9):
            raise ValueError("maps must share geometry to merge")
        self.map.log_odds = np.clip(self.map.log_odds + other.log_odds,
                                    -self.map.log_odds_cap,
                                    self.map.log_odds_cap)
        self.updates_applied += 1

    def clear_region(self, x_min: float, y_min: float,
                     x_max: float, y_max: float) -> None:
        """Reset a world-space rectangle to pure unknown."""
        col0, row0 = self.map.world_to_grid(x_min, y_min)
        col1, row1 = self.map.world_to_grid(x_max, y_max)
        r0 = max(0, row0)
        r1 = min(self.map.height, row1 + 1)
        c0 = max(0, col0)
        c1 = min(self.map.width, col1 + 1)
        if r1 > r0 and c1 > c0:
            self.map.log_odds[r0:r1, c0:c1] = 0.0
        self.updates_applied += 1


def _point_in_polygon(px: float, py: float,
                      polygon: list) -> bool:
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > py) != (y2 > py):
            x_intersect = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
            if px < x_intersect:
                inside = not inside
    return inside
