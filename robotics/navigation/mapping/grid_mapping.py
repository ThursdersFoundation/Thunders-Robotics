"""Ray-casting grid mapping (Bresenham free-space marking + hit marking)."""
from __future__ import annotations

import numpy as np


def bresenham_line(c0, c1):
    """All grid cells on the integer line from c0 to c1 (inclusive)."""
    x0, y0 = int(c0[1]), int(c0[0])   # (col, row) working coordinates
    x1, y1 = int(c1[1]), int(c1[0])
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    cells = []
    while True:
        cells.append((y0, x0))
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy
    return cells


class GridMapper:
    """Occupancy-grid mapper fed by (pose, scan) pairs."""

    def __init__(self, grid):
        self.grid = grid

    def beam_endpoint(self, pose, angle, beam_range):
        """World coordinates of a beam end (clipped to max_range)."""
        x, y, theta = float(pose[0]), float(pose[1]), float(pose[2])
        return (x + beam_range * np.cos(theta + angle),
                y + beam_range * np.sin(theta + angle))

    def update(self, pose, ranges, angles, max_range):
        """One lidar update: mark free space along rays, hits at endpoints."""
        ranges = np.asarray(ranges, dtype=float).ravel()
        angles = np.asarray(angles, dtype=float).ravel()
        pose_cell = self.grid.world_to_cell(pose[:2])
        for beam_range, angle in zip(ranges, angles):
            beam_range = float(min(max(beam_range, 0.0), max_range))
            endpoint = self.beam_endpoint(pose, angle, beam_range)
            end_cell = self.grid.world_to_cell(endpoint)
            cells = bresenham_line(pose_cell, end_cell)
            hit = beam_range < max_range - 1e-6
            for cell in cells[:-1]:
                self.grid.update_cell(cell, occupied=False)
            if hit and self.grid.in_bounds(end_cell):
                self.grid.update_cell(end_cell, occupied=True)

    def occupancy(self):
        return self.grid.occupancy_array()


def cast_ray(grid, x, y, angle, max_range):
    """Expected sensor range from (x, y) along angle via coarse ray marching."""
    step = grid.resolution * 0.5
    d = step
    cos_a, sin_a = np.cos(angle), np.sin(angle)
    while d < max_range:
        cell = grid.world_to_cell((x + d * cos_a, y + d * sin_a))
        if grid.is_occupied(cell):
            return float(d)
        d += step
    return float(max_range)
