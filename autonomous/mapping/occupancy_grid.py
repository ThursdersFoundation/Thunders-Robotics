"""Occupancy grid - the discrete map used for planning.

ROS-style cell semantics: ``-1`` unknown, ``0`` free, ``100`` occupied,
with values in between for soft evidence.  Grid axes are aligned with
the world axes (origin yaw is stored but expected to be 0 by planners).

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Iterable, List, Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Pose, Point2D

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


def bresenham_line(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
    """Integer cells along the segment (x0, y0) -> (x1, y1)."""
    cells: List[Tuple[int, int]] = []
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return cells


class OccupancyGrid:
    """2D occupancy grid in the ROS map_server convention.

    The origin is the world position of the **bottom-left** cell's
    corner.  Indexing is ``[row, col]`` with row 0 at the bottom
    (i.e. ``data[0, 0]`` is the lowest-left cell).
    """

    def __init__(self, resolution: float, width: int, height: int,
                 origin: Optional[Pose] = None,
                 data: Optional[np.ndarray] = None):
        if resolution <= 0.0:
            raise ValueError("resolution must be positive")
        if width <= 0 or height <= 0:
            raise ValueError("grid dimensions must be positive")
        self.resolution = float(resolution)
        self.width = int(width)
        self.height = int(height)
        self.origin = origin if origin is not None else Pose()
        # Bumped on every mutation so caches (e.g. planner/DWA safety
        # fields) can detect stale data.  Direct ``data`` array writes
        # bypass this - use the mutator methods.
        self.version = 0
        if data is not None:
            arr = np.asarray(data)
            if arr.shape != (self.height, self.width):
                raise ValueError(f"data shape {arr.shape} does not match "
                                 f"({self.height}, {self.width})")
            self.data = arr.astype(np.int16)
        else:
            self.data = np.full((self.height, self.width), UNKNOWN,
                                dtype=np.int16)

    # ------------------------------------------------------------------ #
    # Frame conversions
    # ------------------------------------------------------------------ #
    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        """World coordinates -> (col, row) cell indices."""
        col = math.floor((x - self.origin.x) / self.resolution)
        row = math.floor((y - self.origin.y) / self.resolution)
        return col, row

    def grid_to_world(self, col: int, row: int) -> Tuple[float, float]:
        """Cell indices -> world coordinates of the cell centre."""
        x = self.origin.x + (col + 0.5) * self.resolution
        y = self.origin.y + (row + 0.5) * self.resolution
        return x, y

    def is_in_bounds(self, col: int, row: int) -> bool:
        return 0 <= col < self.width and 0 <= row < self.height

    # ------------------------------------------------------------------ #
    # Cell access
    # ------------------------------------------------------------------ #
    def get_cell(self, col: int, row: int, default: int = UNKNOWN) -> int:
        if not self.is_in_bounds(col, row):
            return default
        return int(self.data[row, col])

    def set_cell(self, col: int, row: int, value: int) -> None:
        if self.is_in_bounds(col, row):
            self.data[row, col] = np.clip(int(value), -1, 100)
            self.version += 1

    def is_occupied(self, col: int, row: int) -> bool:
        return self.get_cell(col, row) >= OCCUPIED

    def is_free(self, col: int, row: int, allow_unknown: bool = False) -> bool:
        value = self.get_cell(col, row)
        return value == FREE or (allow_unknown and value == UNKNOWN)

    def is_unknown(self, col: int, row: int) -> bool:
        return self.get_cell(col, row) == UNKNOWN

    # ------------------------------------------------------------------ #
    # Bulk operations
    # ------------------------------------------------------------------ #
    def get_occupied_cells(self) -> List[Tuple[int, int]]:
        rows, cols = np.nonzero(self.data >= OCCUPIED)
        return [(int(c), int(r)) for r, c in zip(rows, cols)]

    def set_world_region(self, x_min: float, y_min: float, x_max: float,
                         y_max: float, value: int) -> None:
        """Set all cells inside a world-space rectangle."""
        c0, r0 = self.world_to_grid(x_min, y_min)
        c1, r1 = self.world_to_grid(x_max, y_max)
        r0, r1 = max(r0, 0), min(r1 + 1, self.height)
        c0, c1 = max(c0, 0), min(c1 + 1, self.width)
        if r1 > r0 and c1 > c0:
            self.data[r0:r1, c0:c1] = np.clip(int(value), -1, 100)
            self.version += 1

    def mark_world_point(self, x: float, y: float, value: int) -> None:
        col, row = self.world_to_grid(x, y)
        self.set_cell(col, row, value)

    def clone(self) -> "OccupancyGrid":
        return OccupancyGrid(self.resolution, self.width, self.height,
                             Pose(self.origin.x, self.origin.y,
                                  self.origin.theta),
                             self.data.copy())

    def inflate(self, radius: float) -> "OccupancyGrid":
        """Return a new grid with obstacles grown by ``radius`` metres.

        Used to pre-compute a planning grid that keeps the robot centre
        away from obstacles by at least its circumradius.
        """
        radius_cells = int(math.ceil(radius / self.resolution))
        inflated = self.clone()
        if radius_cells <= 0:
            return inflated
        occupied = self.data >= OCCUPIED
        kernel_extent = radius_cells
        occupied_rows, occupied_cols = np.nonzero(occupied)
        for r, c in zip(occupied_rows, occupied_cols):
            r0 = max(0, r - kernel_extent)
            r1 = min(self.height, r + kernel_extent + 1)
            c0 = max(0, c - kernel_extent)
            c1 = min(self.width, c + kernel_extent + 1)
            rows_idx = np.arange(r0, r1)[:, None] - r
            cols_idx = np.arange(c0, c1)[None, :] - c
            dist = np.sqrt(rows_idx.astype(float) ** 2
                           + cols_idx.astype(float) ** 2)
            window = inflated.data[r0:r1, c0:c1]  # view: writes propagate
            window[dist <= radius_cells] = OCCUPIED
        return inflated

    def to_probability_array(self) -> np.ndarray:
        """Float probabilities in [0, 1]; unknown becomes NaN."""
        prob = np.full(self.data.shape, np.nan)
        known = self.data >= 0
        prob[known] = self.data[known] / 100.0
        return prob

    def to_ascii(self, max_width: int = 60) -> str:
        """Compact text rendering ('#' occupied, '.' free, '?' unknown)."""
        step = max(1, math.ceil(self.width / max_width))
        lines = []
        for row in range(self.height - 1, -1, -step):
            chars = []
            for col in range(0, self.width, step):
                value = self.data[row, col]
                if value >= OCCUPIED:
                    chars.append("#")
                elif value == UNKNOWN:
                    chars.append("?")
                else:
                    chars.append(".")
            lines.append("".join(chars))
        return "\n".join(lines)
