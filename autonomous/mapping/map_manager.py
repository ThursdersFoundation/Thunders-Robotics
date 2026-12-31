"""Map manager - façade of the mapping subsystem.

Owns the current working map, feeds scans into it (with poses supplied
by localization or SLAM), snapshots inflated planning grids and
delegates persistence to the loader/saver modules.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Pose
from .grid_map import GridMap
from .occupancy_grid import OccupancyGrid
from .map_builder import MapBuilder
from .map_updater import MapUpdater
from .mapping_config import MappingConfig
from . import map_loader, map_saver


class MapManager:
    """Central registry + update pipeline for maps.

    Use it in one of two modes:

    * **Known poses** (mapping with localization running separately)::
          mm = MapManager()
          mm.integrate_scan(pose, ranges, angles)
    * **With SLAM** - let :class:`GridSLAM` own its map and only use
      this manager for persistence and planning-grid snapshots.
    """

    def __init__(self, config: Optional[MappingConfig] = None,
                 grid_map: Optional[GridMap] = None):
        self.config = config if config is not None else MappingConfig()
        self.map = grid_map if grid_map is not None else GridMap(
            resolution=self.config.resolution,
            width=self.config.map_width_cells,
            height=self.config.map_height_cells,
            origin=Pose(*self.config.map_origin),
            p_hit=self.config.p_hit, p_miss=self.config.p_miss,
            log_odds_cap=self.config.log_odds_cap)
        self.builder = MapBuilder(self.map, self.config.max_range,
                                  self.config.min_range)
        self.updater = MapUpdater(self.map, self.config.forgetting_factor)

        self._planning_grid: Optional[OccupancyGrid] = None
        self._planning_grid_dirty = True
        self.scans_processed = 0

    # ------------------------------------------------------------------ #
    # Building
    # ------------------------------------------------------------------ #
    def integrate_scan(self, pose: Pose, ranges, angles) -> int:
        """Add one scan at a known pose; returns beams used."""
        used = self.builder.integrate_scan(pose, ranges, angles)
        self.scans_processed += 1
        self._planning_grid_dirty = True
        return used

    def mark_obstacle(self, x: float, y: float, radius: float = 0.1) -> None:
        self.updater.mark_circle(x, y, radius)
        self._planning_grid_dirty = True

    def clear_area(self, x_min: float, y_min: float,
                   x_max: float, y_max: float) -> None:
        self.updater.clear_region(x_min, y_min, x_max, y_max)
        self._planning_grid_dirty = True

    def decay_evidence(self, factor: float = 0.0) -> None:
        self.updater.decay(factor)
        self._planning_grid_dirty = True

    # ------------------------------------------------------------------ #
    # Planning snapshots
    # ------------------------------------------------------------------ #
    def get_planning_grid(self, inflation_radius: float = 0.0,
                          refresh: bool = False) -> OccupancyGrid:
        """Discrete grid for planners (cached; inflate on demand).

        ``inflation_radius`` grows obstacles so planners keep clearance
        around the robot footprint.
        """
        if self._planning_grid is None or refresh or self._planning_grid_dirty:
            self._planning_grid = self.map.to_occupancy_grid()
            self._planning_grid_dirty = False
        if inflation_radius > 0.0:
            return self._planning_grid.inflate(inflation_radius)
        return self._planning_grid

    @property
    def resolution(self) -> float:
        return self.map.resolution

    def is_occupied_world(self, x: float, y: float,
                          threshold: float = 0.65) -> bool:
        col, row = self.map.world_to_grid(x, y)
        return self.map.is_occupied(col, row, threshold)

    def map_coverage(self) -> Tuple[int, int]:
        """(known_cells, occupied_cells) - simple map completeness metric."""
        prob = self.map.probability_array()
        known = int(np.sum((prob > 0.51) | (prob < 0.49)))
        occupied = int(np.sum(prob >= 0.65))
        return known, occupied

    # ------------------------------------------------------------------ #
    # Persistence
    # ------------------------------------------------------------------ #
    def save(self, base_path: str, npz: bool = False) -> str:
        if npz:
            return map_saver.save_map_npz(
                self.map.to_occupancy_grid(), base_path)
        return map_saver.save_grid_map(self.map, base_path)

    def load_npz(self, path: str) -> None:
        """Replace the working map with a saved one."""
        grid = map_loader.load_map_npz(path)
        self.map = GridMap.from_occupancy_grid(grid)
        self.builder = MapBuilder(self.map, self.config.max_range,
                                  self.config.min_range)
        self.updater = MapUpdater(self.map, self.config.forgetting_factor)
        self._planning_grid_dirty = True

    def load_pgm(self, yaml_path: str) -> None:
        grid = map_loader.load_map_pgm(yaml_path)
        self.map = GridMap.from_occupancy_grid(grid)
        self.builder = MapBuilder(self.map, self.config.max_range,
                                  self.config.min_range)
        self.updater = MapUpdater(self.map, self.config.forgetting_factor)
        self._planning_grid_dirty = True
