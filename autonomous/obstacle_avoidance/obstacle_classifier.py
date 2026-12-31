"""Obstacle classification - static vs. dynamic, coarse size classes.

Feeds on tracker output: speed estimate + update history decide whether
an obstacle is moving (with hysteresis so a single noisy frame cannot
flip the class), and the enclosing radius yields a size bucket used by
the avoidance strategy (e.g. drive around vs. emergency stop).

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import Dict, List, Optional

from .obstacle_config import ObstacleConfig
from .obstacle_tracker import TrackedObstacle


class MotionKind(Enum):
    STATIC = auto()
    DYNAMIC = auto()
    UNKNOWN = auto()


class SizeClass(Enum):
    SMALL = auto()    # cone / ball / small game piece
    MEDIUM = auto()   # tote / box / small robot
    LARGE = auto()    # wall segment / robot cluster


@dataclass
class ObstacleClassification:
    motion: MotionKind
    size: SizeClass
    confidence: float          # 0..1, grows with track age

    @property
    def is_dynamic(self) -> bool:
        return self.motion is MotionKind.DYNAMIC

    def __str__(self) -> str:  # pragma: no cover - debug helper
        return (f"{self.motion.name}/{self.size.name}"
                f" (conf {self.confidence:.2f})")


class ObstacleClassifier:
    """Classifies tracked obstacles into motion/size buckets."""

    # Size thresholds on the enclosing-circle radius (metres).
    SMALL_MAX_RADIUS = 0.15
    MEDIUM_MAX_RADIUS = 0.40

    def __init__(self, config: Optional[ObstacleConfig] = None):
        self.config = config if config is not None else ObstacleConfig()
        self._below_threshold_count: Dict[int, int] = {}
        self._classification: Dict[int, ObstacleClassification] = {}

    # ------------------------------------------------------------------ #
    def classify(self, track: TrackedObstacle
                 ) -> ObstacleClassification:
        """Classify one track; hysteresis smooths frame-to-frame flips."""
        cfg = self.config
        tid = track.track_id

        was_dynamic = self._classification.get(
            tid, ObstacleClassification(MotionKind.UNKNOWN, SizeClass.MEDIUM, 0.0)
        ).motion is MotionKind.DYNAMIC

        if track.speed > cfg.dynamic_speed_threshold:
            motion = MotionKind.DYNAMIC
            self._below_threshold_count[tid] = 0
        else:
            count = self._below_threshold_count.get(tid, 0) + 1
            self._below_threshold_count[tid] = count
            # A dynamic track only degrades to static after sustained
            # slow observations; a fresh track starts unknown.
            if was_dynamic:
                motion = (MotionKind.STATIC
                          if count >= cfg.static_confirm_updates
                          else MotionKind.DYNAMIC)
            else:
                motion = (MotionKind.STATIC
                          if track.age >= cfg.static_confirm_updates
                          else MotionKind.UNKNOWN)

        if track.radius <= self.SMALL_MAX_RADIUS:
            size = SizeClass.SMALL
        elif track.radius <= self.MEDIUM_MAX_RADIUS:
            size = SizeClass.MEDIUM
        else:
            size = SizeClass.LARGE

        confidence = min(1.0, track.age / max(cfg.static_confirm_updates * 3, 1))
        classification = ObstacleClassification(motion, size, confidence)
        self._classification[tid] = classification
        return classification

    def classify_all(self, tracks: List[TrackedObstacle]
                     ) -> Dict[int, ObstacleClassification]:
        """Classify every track; returns {track_id: classification}."""
        return {track.track_id: self.classify(track) for track in tracks}

    def forget(self, track_id: int) -> None:
        """Drop bookkeeping for a dead track."""
        self._below_threshold_count.pop(track_id, None)
        self._classification.pop(track_id, None)

    def reset(self) -> None:
        self._below_threshold_count.clear()
        self._classification.clear()
