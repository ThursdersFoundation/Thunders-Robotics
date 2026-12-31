"""Point cloud map - accumulation of 3D sensor points.

Stores an (N, 3) cloud with per-point timestamps, supports voxel-grid
downsampling, rigid transforms and projection to a 2D occupancy grid
for planning.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Pose
from .occupancy_grid import OccupancyGrid


class PointCloudMap:
    """A growable 3D point cloud with map-style operations."""

    def __init__(self, capacity: int = 2_000_000):
        self._points = np.zeros((0, 3), dtype=float)
        self._times = np.zeros((0,), dtype=float)
        self.capacity = int(capacity)

    # ------------------------------------------------------------------ #
    # Population
    # ------------------------------------------------------------------ #
    def __len__(self) -> int:
        return int(self._points.shape[0])

    @property
    def points(self) -> np.ndarray:
        return self._points

    def add_points(self, points, timestamp: float = 0.0) -> None:
        """Append an (N, 3) array of points."""
        pts = np.asarray(points, dtype=float).reshape(-1, 3)
        if pts.shape[0] == 0:
            return
        if len(self) + pts.shape[0] > self.capacity:
            keep = self.capacity - pts.shape[0]
            if keep <= 0:  # incoming batch alone exceeds capacity: keep newest
                self._points = pts[-self.capacity:]
                self._times = np.full(len(self), timestamp)
                return
            self._points = self._points[-keep:]
            self._times = self._times[-keep:]
        self._points = np.vstack([self._points, pts])
        self._times = np.concatenate([self._times,
                                      np.full(pts.shape[0], timestamp)])

    def transform(self, pose: Pose, points_in_local: bool = True) -> None:
        """Rigidly move the whole cloud (e.g. to re-anchor the frame)."""
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        R2 = np.array([[c, -s], [s, c]])
        if points_in_local:
            xy = self._points[:, :2] @ R2.T + np.array([pose.x, pose.y])
        else:  # apply the inverse transform instead
            R2 = R2.T
            xy = (self._points[:, :2] - np.array([pose.x, pose.y])) @ R2.T
        self._points = np.column_stack([xy, self._points[:, 2]])

    def clear(self) -> None:
        self._points = np.zeros((0, 3), dtype=float)
        self._times = np.zeros((0,), dtype=float)

    def crop(self, x_range, y_range,
             z_range: Optional[Tuple[float, float]] = None) -> None:
        """Keep only the points inside the given ranges."""
        mask = ((self._points[:, 0] >= min(x_range))
                & (self._points[:, 0] <= max(x_range))
                & (self._points[:, 1] >= min(y_range))
                & (self._points[:, 1] <= max(y_range)))
        if z_range is not None:
            mask &= (self._points[:, 2] >= min(z_range))
            mask &= (self._points[:, 2] <= max(z_range))
        self._points = self._points[mask]
        self._times = self._times[mask]

    # ------------------------------------------------------------------ #
    # Processing
    # ------------------------------------------------------------------ #
    def bounds(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """(min_corner, max_corner) or None when empty."""
        if len(self) == 0:
            return None
        return (self._points.min(axis=0), self._points.max(axis=0))

    def voxel_downsample(self, leaf_size: float) -> np.ndarray:
        """Classic voxel-grid downsample - one point per occupied voxel."""
        if len(self) == 0 or leaf_size <= 0.0:
            return self._points.copy()
        origin = self._points.min(axis=0)
        indices = np.floor((self._points - origin) / leaf_size).astype(np.int64)
        # Unique voxel representatives: first point per voxel id.
        _, first = np.unique(indices, axis=0, return_index=True)
        return self._points[np.sort(first)]

    def project_to_occupancy_grid(self, resolution: float = 0.1,
                                  z_range: Tuple[float, float] = (0.0, 1.5),
                                  padding: float = 1.0) -> OccupancyGrid:
        """Flatten the cloud into a 2D occupancy grid.

        Points whose z falls in ``z_range`` mark cells as occupied; cells
        stay unknown otherwise (they get resolved by laser ray casting).
        """
        if len(self) == 0:
            return OccupancyGrid(resolution, 1, 1)
        lo, hi = self.bounds()
        x_min, y_min = lo[0] - padding, lo[1] - padding
        x_max, y_max = hi[0] + padding, hi[1] + padding
        width = max(1, int(math.ceil((x_max - x_min) / resolution)))
        height = max(1, int(math.ceil((y_max - y_min) / resolution)))
        grid = OccupancyGrid(resolution, width, height,
                             Pose(x_min, y_min, 0.0))
        mask = ((self._points[:, 2] >= z_range[0])
                & (self._points[:, 2] <= z_range[1]))
        pts = self._points[mask]
        if pts.shape[0]:
            cols = np.floor((pts[:, 0] - x_min) / resolution).astype(int)
            rows = np.floor((pts[:, 1] - y_min) / resolution).astype(int)
            valid = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
            grid.data[rows[valid], cols[valid]] = 100
        return grid
