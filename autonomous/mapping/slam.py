"""Lightweight grid-based SLAM (scan matching + occupancy mapping).

Pipeline per step:
1. Predict the pose from odometry (unicycle model).
2. Correlative scan matching refines the pose against the map built so
   far (skipped while the map is still empty).
3. The matched scan is integrated into a log-odds grid.

This is intentionally a compact, dependency-free estimator - good for
small robots and classroom settings; it is not a full graph-SLAM
back-end.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Pose, Twist
from ..localization.coordinate_transform import normalize_angle
from .grid_map import GridMap
from .map_builder import MapBuilder
from .mapping_config import MappingConfig


class GridSLAM:
    """2D SLAM: odometry prediction + correlative scan matching + mapping."""

    def __init__(self, config: Optional[MappingConfig] = None,
                 grid_map: Optional[GridMap] = None):
        self.config = config if config is not None else MappingConfig()
        if grid_map is not None:
            self.map = grid_map
        else:
            self.map = GridMap(
                resolution=self.config.resolution,
                width=self.config.map_width_cells,
                height=self.config.map_height_cells,
                origin=Pose(*self.config.map_origin),
                p_hit=self.config.p_hit, p_miss=self.config.p_miss)
        self.builder = MapBuilder(self.map,
                                  max_range=self.config.max_range,
                                  min_range=self.config.min_range)
        self._pose = Pose(self.config.initial_x, self.config.initial_y,
                          self.config.initial_theta)
        self._twist = Twist()
        self.steps = 0
        self.last_match_correction = (0.0, 0.0, 0.0)

    # ------------------------------------------------------------------ #
    @property
    def pose(self) -> Pose:
        return Pose(self._pose.x, self._pose.y, self._pose.theta)

    def reset(self, pose: Optional[Pose] = None) -> None:
        self._pose = pose if pose is not None else Pose()
        self.map.log_odds[:] = 0.0
        self.steps = 0

    # ------------------------------------------------------------------ #
    def step(self, ranges, angles, v: float, w: float, dt: float) -> Pose:
        """One SLAM cycle: predict -> match -> map -> return the pose."""
        if dt > 0.0:
            self._twist = Twist(v, w)
        predicted = self._predict(v, w, dt)

        if self.steps == 0 or self._map_is_empty():
            self._pose = predicted
        else:
            self._pose = self._scan_match(predicted, ranges, angles)

        self.builder.integrate_scan(self._pose, ranges, angles)
        self.steps += 1
        return self.pose

    # ------------------------------------------------------------------ #
    def _predict(self, v: float, w: float, dt: float) -> Pose:
        if dt <= 0.0:
            return Pose(self._pose.x, self._pose.y, self._pose.theta)
        th = self._pose.theta
        if abs(w) < 1e-9:
            return Pose(self._pose.x + v * dt * math.cos(th),
                        self._pose.y + v * dt * math.sin(th), th)
        return Pose(self._pose.x + (v / w) * (math.sin(th + w * dt) - math.sin(th)),
                    self._pose.y - (v / w) * (math.cos(th + w * dt) - math.cos(th)),
                    normalize_angle(th + w * dt))

    def _map_is_empty(self) -> bool:
        return float(np.max(np.abs(self.map.log_odds))) < 0.5

    def _scan_match(self, predicted: Pose, ranges, angles) -> Pose:
        """Correlative matching over a small window around the prediction."""
        ranges = np.asarray(ranges, dtype=float)
        angles = np.asarray(angles, dtype=float)
        valid = np.isfinite(ranges) & (ranges <= self.config.max_range) \
            & (ranges >= self.config.min_range)
        r, a = ranges[valid], angles[valid]
        if r.size < self.config.min_match_points:
            return predicted

        cfg = self.config
        best_pose = predicted
        best_score = -1.0
        best_correction = (0.0, 0.0, 0.0)
        prob = self.map.probability_array()  # cached for the search

        # Pre-compute scan endpoints in the sensor frame.
        local_x = r * np.cos(a)
        local_y = r * np.sin(a)

        for dth in np.arange(-cfg.match_angle_window,
                             cfg.match_angle_window + 1e-9,
                             cfg.match_angle_step):
            cos_t, sin_t = math.cos(predicted.theta + dth), math.sin(predicted.theta + dth)
            rot_x = cos_t * local_x - sin_t * local_y
            rot_y = sin_t * local_x + cos_t * local_y
            for dx in np.arange(-cfg.match_linear_window,
                                cfg.match_linear_window + 1e-9,
                                cfg.match_linear_step):
                for dy in np.arange(-cfg.match_linear_window,
                                    cfg.match_linear_window + 1e-9,
                                    cfg.match_linear_step):
                    wx = rot_x + predicted.x + dx
                    wy = rot_y + predicted.y + dy
                    cols = np.floor((wx - self.map.origin.x)
                                    / self.map.resolution).astype(int)
                    rows = np.floor((wy - self.map.origin.y)
                                    / self.map.resolution).astype(int)
                    inb = (cols >= 0) & (cols < self.map.width) & \
                          (rows >= 0) & (rows < self.map.height)
                    if not np.any(inb):
                        continue
                    scores = prob[rows[inb], cols[inb]]
                    # Reward occupied evidence, ignore free/unknown.
                    evidence = np.clip(2.0 * (scores - 0.5), 0.0, None)
                    score = float(np.sum(evidence))
                    # Mild penalty for straying from the odometry prior.
                    prior_penalty = (abs(dx) + abs(dy)) * cfg.match_prior_weight \
                        + abs(dth) * cfg.match_prior_weight * 2.0
                    score -= prior_penalty
                    if score > best_score:
                        best_score = score
                        best_pose = Pose(predicted.x + dx, predicted.y + dy,
                                         normalize_angle(predicted.theta + dth))
                        best_correction = (float(dx), float(dy), float(dth))

        self.last_match_correction = best_correction
        return best_pose

    # ------------------------------------------------------------------ #
    def get_planning_grid(self, free_threshold: float = 0.35,
                          occupied_threshold: float = 0.65):
        """Snapshot of the map as a discrete occupancy grid."""
        return self.map.to_occupancy_grid(free_threshold, occupied_threshold)

    def get_velocity(self) -> Twist:
        return Twist(self._twist.linear, self._twist.angular)
