"""Obstacle tracking - persistent tracks with velocity estimates.

Associates per-scan detections to tracks with nearest-neighbour gating,
runs a constant-velocity Kalman filter per track and ages out tracks
that stop being observed.  The velocity estimates drive the dynamic vs.
static classification and predictive avoidance (VO / TTC).

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from ..localization.kalman_filter import ConstantVelocityKF
from ..localization.pose_estimator import Point2D
from .obstacle_config import ObstacleConfig
from .obstacle_detector import Detection


@dataclass
class TrackedObstacle:
    """Public view of one tracked obstacle."""
    track_id: int
    position: Point2D
    velocity: Point2D
    radius: float
    age: int                 # number of associated updates
    misses: int              # consecutive scans without an association
    speed: float = field(default=0.0, init=False)

    def __post_init__(self) -> None:
        self.speed = math.hypot(self.velocity.x, self.velocity.y)

    def position_at(self, t: float) -> Point2D:
        """Constant-velocity prediction ``t`` seconds ahead."""
        return Point2D(self.position.x + self.velocity.x * t,
                       self.position.y + self.velocity.y * t)


@dataclass
class _Track:
    track_id: int
    kf: ConstantVelocityKF
    radius: float
    age: int = 1
    misses: int = 0


class ObstacleTracker:
    """Multi-object tracker over :class:`Detection` lists."""

    def __init__(self, config: Optional[ObstacleConfig] = None):
        self.config = config if config is not None else ObstacleConfig()
        self._tracks: Dict[int, _Track] = {}
        self._next_id = 1
        self.last_tracks: List[TrackedObstacle] = []

    # ------------------------------------------------------------------ #
    def update(self, detections: List[Detection],
               dt: float) -> List[TrackedObstacle]:
        """One tracker cycle: predict, associate, correct, prune."""
        cfg = self.config

        # 1. Predict every existing track forward.
        for track in self._tracks.values():
            track.kf.predict(max(dt, 1e-3))

        # 2. Associate detections to tracks (nearest neighbour, gated).
        unmatched_detections = list(detections)
        assignments: List[Tuple[_Track, Detection]] = []
        for detection in detections:
            best_track, best_dist = None, cfg.gating_distance
            for track in self._tracks.values():
                px, py = track.kf.position()
                dist = math.hypot(px - detection.centroid.x,
                                  py - detection.centroid.y)
                if dist < best_dist:
                    best_track, best_dist = track, dist
            if best_track is not None:
                assignments.append((best_track, detection))
                unmatched_detections.remove(detection)

        # 3. Correct matched tracks.
        for track, detection in assignments:
            track.kf.update_position(detection.centroid.x,
                                     detection.centroid.y,
                                     cfg.track_measurement_sigma)
            track.age += 1
            track.misses = 0
            track.radius = max(track.radius, detection.radius)

        # 4. Age out unmatched tracks.
        for track_id in list(self._tracks.keys()):
            track = self._tracks[track_id]
            if track_id not in {t.track_id for t, _ in assignments}:
                track.misses += 1
            if track.misses > cfg.max_missed_updates:
                del self._tracks[track_id]

        # 5. Spawn new tracks for remaining detections.
        for detection in unmatched_detections:
            kf = ConstantVelocityKF(
                initial_xy=(detection.centroid.x, detection.centroid.y),
                initial_covariance=0.2,
                sigma_accel=cfg.track_process_sigma,
                sigma_meas=cfg.track_measurement_sigma)
            self._tracks[self._next_id] = _Track(self._next_id, kf,
                                                 detection.radius)
            self._next_id += 1

        self.last_tracks = self.get_tracks()
        return self.last_tracks

    # ------------------------------------------------------------------ #
    def get_tracks(self) -> List[TrackedObstacle]:
        """Snapshot of all live tracks (position + velocity)."""
        tracks: List[TrackedObstacle] = []
        for track in self._tracks.values():
            state = track.kf.state
            tracks.append(TrackedObstacle(
                track_id=track.track_id,
                position=Point2D(float(state[0]), float(state[1])),
                velocity=Point2D(float(state[2]), float(state[3])),
                radius=track.radius,
                age=track.age,
                misses=track.misses))
        return tracks

    def get_dynamic_tracks(self, tracks: Optional[List[TrackedObstacle]] = None,
                           speed_threshold: Optional[float] = None
                           ) -> List[TrackedObstacle]:
        """Filter ``tracks`` (defaults to the tracker's own) by speed."""
        threshold = speed_threshold if speed_threshold is not None else \
            self.config.dynamic_speed_threshold
        candidates = tracks if tracks is not None else self.get_tracks()
        return [t for t in candidates if t.speed > threshold]

    @property
    def num_tracks(self) -> int:
        return len(self._tracks)

    def reset(self) -> None:
        self._tracks.clear()
        self.last_tracks = []
