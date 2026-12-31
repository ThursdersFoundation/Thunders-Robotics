"""Map builder - occupancy mapping from laser scans with known poses.

Implements the classic inverse-range sensor model: every beam marks its
end cell as a hit (occupied) and the traversed cells as misses (free),
updating a :class:`GridMap` in log-odds space.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Pose
from .grid_map import GridMap
from .occupancy_grid import bresenham_line


class MapBuilder:
    """Builds a log-odds occupancy map from range scans.

    Parameters
    ----------
    grid_map:
        Target map (mutated in place).
    max_range:
        Sensor max range in metres; beams beyond it only clear space up
        to ``max_range`` and register no hit.
    min_range:
        Sensor minimum range; shorter readings are dropped.
    sensor_offset:
        (x, y) of the rangefinder in the robot frame.
    """

    def __init__(self, grid_map: GridMap, max_range: float = 10.0,
                 min_range: float = 0.05,
                 sensor_offset: Tuple[float, float] = (0.0, 0.0)):
        self.map = grid_map
        self.max_range = float(max_range)
        self.min_range = float(min_range)
        self.sensor_offset = sensor_offset
        self.scans_integrated = 0

    # ------------------------------------------------------------------ #
    def integrate_scan(self, robot_pose: Pose, ranges, angles) -> int:
        """Integrate one scan; returns the number of beams used."""
        ranges = np.asarray(ranges, dtype=float)
        angles = np.asarray(angles, dtype=float)
        if ranges.shape != angles.shape:
            raise ValueError("ranges and angles must have equal length")

        valid = np.isfinite(ranges) & (ranges >= self.min_range)
        used = 0
        for r, a in zip(ranges[valid], angles[valid]):
            self._integrate_beam(robot_pose, float(r), float(a))
            used += 1
        self.scans_integrated += 1
        return used

    def _integrate_beam(self, robot_pose: Pose, r: float, angle: float
                        ) -> None:
        # Sensor origin in the world frame.
        ox = (robot_pose.x
              + math.cos(robot_pose.theta) * self.sensor_offset[0]
              - math.sin(robot_pose.theta) * self.sensor_offset[1])
        oy = (robot_pose.y
              + math.sin(robot_pose.theta) * self.sensor_offset[0]
              + math.cos(robot_pose.theta) * self.sensor_offset[1])
        hit = r <= self.max_range
        r_eff = r if hit else self.max_range
        world_angle = robot_pose.theta + angle
        ex = ox + r_eff * math.cos(world_angle)
        ey = oy + r_eff * math.sin(world_angle)

        c0, r0_ = self.map.world_to_grid(ox, oy)
        c1, r1_ = self.map.world_to_grid(ex, ey)
        cells = bresenham_line(c0, r0_, c1, r1_)
        if not cells:
            return
        # Free space along the beam (excluding the final hit cell).
        if len(cells) > 1:
            free_cells = cells[:-1] if hit else cells
            cols = [c for c, _ in free_cells]
            rows = [rw for _, rw in free_cells]
            self.map.update_cells(cols, rows, hit=False)
        if hit:
            hc, hr = cells[-1]
            self.map.update_hit(hc, hr)

    # ------------------------------------------------------------------ #
    def integrate_scan_vectorized(self, robot_pose: Pose, ranges, angles
                                  ) -> int:
        """Fast path: one vectorized log-odds update per scan.

        Marks hit cells and clears the bounding-box of each beam is not
        done here - rays use Bresenham per beam, but updates are batched.
        """
        ranges = np.asarray(ranges, dtype=float)
        angles = np.asarray(angles, dtype=float)
        valid = np.isfinite(ranges) & (ranges >= self.min_range)
        ranges, angles = ranges[valid], angles[valid]

        world_angles = robot_pose.theta + angles
        hit = ranges <= self.max_range
        r_eff = np.where(hit, ranges, self.max_range)

        ox = (robot_pose.x + math.cos(robot_pose.theta) * self.sensor_offset[0]
              - math.sin(robot_pose.theta) * self.sensor_offset[1])
        oy = (robot_pose.y + math.sin(robot_pose.theta) * self.sensor_offset[0]
              + math.cos(robot_pose.theta) * self.sensor_offset[1])
        ex = ox + r_eff * np.cos(world_angles)
        ey = oy + r_eff * np.sin(world_angles)

        free_cols, free_rows = [], []
        hit_cols, hit_rows = [], []
        for i in range(len(ranges)):
            c0, r0_ = self.map.world_to_grid(ox, oy)
            c1, r1_ = self.map.world_to_grid(float(ex[i]), float(ey[i]))
            cells = bresenham_line(c0, r0_, c1, r1_)
            if not cells:
                continue
            body = cells[:-1] if hit[i] else cells
            free_cols.extend(c for c, _ in body)
            free_rows.extend(rw for _, rw in body)
            if hit[i]:
                hit_cols.append(cells[-1][0])
                hit_rows.append(cells[-1][1])
        if free_cols:
            self.map.update_cells(free_cols, free_rows, hit=False)
        if hit_cols:
            self.map.update_cells(hit_cols, hit_rows, hit=True)
        self.scans_integrated += 1
        return int(len(ranges))
