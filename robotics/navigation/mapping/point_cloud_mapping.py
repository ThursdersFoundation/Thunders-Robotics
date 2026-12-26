"""Point-cloud accumulation into grid maps with outlier filtering."""
from __future__ import annotations

import numpy as np


class PointCloudMap:
    """Accumulates (x, y) points and converts them into a count grid."""

    def __init__(self):
        self.points = np.zeros((0, 2))

    def add_points(self, points):
        """Append an (n, 2) array of world-frame points."""
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        self.points = np.vstack([self.points, points])

    def filter_outliers(self, radius=0.15, min_neighbors=3):
        """Drop points with fewer than ``min_neighbors`` inside ``radius``."""
        if len(self.points) == 0:
            return 0
        keep = np.zeros(len(self.points), dtype=bool)
        pts = self.points
        # grid-accelerated neighbour count
        cell = radius
        keys = np.floor(pts / cell).astype(int)
        from collections import defaultdict
        buckets = defaultdict(list)
        for i, key in enumerate(map(tuple, keys)):
            buckets[key].append(i)
        for i, key in enumerate(map(tuple, keys)):
            count = 0
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for j in buckets.get((key[0] + dx, key[1] + dy), []):
                        if j != i and np.linalg.norm(
                                pts[i] - pts[j]) <= radius:
                            count += 1
            keep[i] = count >= min_neighbors
        removed = int((~keep).sum())
        self.points = self.points[keep]
        return removed

    def to_grid(self, resolution=0.1, bounds=None, min_count=1):
        """Count / occupancy grids over ``bounds`` (auto from data if None)."""
        if len(self.points) == 0:
            raise ValueError("no points collected yet")
        pts = self.points
        if bounds is None:
            lo = pts.min(axis=0) - resolution
            hi = pts.max(axis=0) + resolution
            bounds = (lo[0], lo[1], hi[0], hi[1])
        xmin, ymin, xmax, ymax = bounds
        width = max(1, int(np.ceil((xmax - xmin) / resolution)))
        height = max(1, int(np.ceil((ymax - ymin) / resolution)))
        counts = np.zeros((height, width), dtype=int)
        cols = np.clip(((pts[:, 0] - xmin) / resolution).astype(int), 0,
                       width - 1)
        rows = np.clip(((pts[:, 1] - ymin) / resolution).astype(int), 0,
                       height - 1)
        for r, c in zip(rows, cols):
            counts[r, c] += 1
        return counts, counts >= min_count
