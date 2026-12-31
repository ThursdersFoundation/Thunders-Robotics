"""Obstacle detection from laser scans.

Clusters the return points of a planar scan using adaptive breakpoint
detection (the spacing threshold grows with range and beam spacing),
then fits each cluster to a circular obstacle with a centroid and an
effective radius.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Point2D, Pose
from .obstacle_config import ObstacleConfig


@dataclass
class Detection:
    """One detected obstacle from a single scan."""
    centroid: Point2D                 # in the output frame (world if pose given)
    radius: float                     # enclosing circle radius (m)
    num_points: int
    mean_range: float                 # average range (m)
    points: List[Point2D] = field(default_factory=list)

    @property
    def extent(self) -> float:
        """2 x radius - approximates the obstacle diameter."""
        return 2.0 * self.radius


class ObstacleDetector:
    """Turns raw (ranges, angles) scans into obstacle detections."""

    def __init__(self, config: Optional[ObstacleConfig] = None):
        self.config = config if config is not None else ObstacleConfig()
        self.last_detections: List[Detection] = []

    # ------------------------------------------------------------------ #
    def detect(self, ranges, angles, pose: Optional[Pose] = None
               ) -> List[Detection]:
        """Cluster one scan into detections.

        ``ranges``/``angles`` are the raw sensor arrays; ``pose`` (if
        given) places the detections in the world frame, otherwise they
        stay in the sensor frame.
        """
        cfg = self.config
        ranges = np.asarray(ranges, dtype=float)
        angles = np.asarray(angles, dtype=float)
        if ranges.shape != angles.shape:
            raise ValueError("ranges and angles must have equal length")
        if ranges.size < 3:
            self.last_detections = []
            return []

        valid = (np.isfinite(ranges)
                 & (ranges >= 0.02)
                 & (ranges <= cfg.max_detection_range))
        idx = np.nonzero(valid)[0]

        # Sort by angle so consecutive indices are adjacent beams.
        idx = idx[np.argsort(angles[idx])]

        # Nominal beam spacing drives the adaptive gap threshold (the
        # threshold grows with range: adjacent beams spread apart).
        if angles.size > 1:
            nominal_spacing = float(np.median(np.abs(np.diff(angles))))
        else:
            nominal_spacing = 0.0

        # Sensor-frame hit points.
        local = np.column_stack([ranges[idx] * np.cos(angles[idx]),
                                 ranges[idx] * np.sin(angles[idx])])
        beam_idx = idx  # original indices, for range lookups

        clusters: List[np.ndarray] = []
        current: List[int] = [0]
        for k in range(1, len(local)):
            gap = float(np.linalg.norm(local[k] - local[k - 1]))
            threshold = (cfg.cluster_distance_threshold
                         + cfg.cluster_range_factor * nominal_spacing
                         * max(ranges[beam_idx[k]],
                               ranges[beam_idx[k - 1]]))
            if gap <= threshold:
                current.append(k)
            else:
                if len(current) >= cfg.min_cluster_size:
                    clusters.append(np.array(current, dtype=int))
                current = [k]
        if len(current) >= cfg.min_cluster_size:
            clusters.append(np.array(current, dtype=int))

        # Transform to world once, if requested.
        if pose is not None:
            c, s = math.cos(pose.theta), math.sin(pose.theta)
            world = local @ np.array([[c, s], [-s, c]]) + \
                np.array([pose.x, pose.y])
            points_per_cluster = [world[cl] for cl in clusters]
            ranges_per_cluster = [ranges[beam_idx[cl]] for cl in clusters]
        else:
            points_per_cluster = [local[cl] for cl in clusters]
            ranges_per_cluster = [ranges[beam_idx[cl]] for cl in clusters]

        detections: List[Detection] = []
        for pts, rr in zip(points_per_cluster, ranges_per_cluster):
            centroid = Point2D(float(pts[:, 0].mean()), float(pts[:, 1].mean()))
            radius = float(np.max(np.linalg.norm(pts - np.array(
                [centroid.x, centroid.y]), axis=1)))
            detections.append(Detection(
                centroid=centroid, radius=max(radius, 0.05),
                num_points=int(pts.shape[0]),
                mean_range=float(rr.mean()),
                points=[Point2D(float(p[0]), float(p[1])) for p in pts]))

        self.last_detections = detections
        return detections
