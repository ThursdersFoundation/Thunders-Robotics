"""Sensor fusion utilities.

* :func:`fuse_gaussians` - inverse-covariance (weighted) fusion of
  Gaussian position estimates.
* :class:`SensorFusion` - named-sensor registry producing a fused
  position from an arbitrary number of noisy position providers.
* :class:`ComplementaryFilter` - classic orientation fusion of a
  high-rate gyro with a drift-free but noisy absolute heading source.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .coordinate_transform import normalize_angle
from .pose_estimator import Point2D


def fuse_gaussians(means: Sequence[np.ndarray],
                   covariances: Sequence[np.ndarray]
                   ) -> Tuple[np.ndarray, np.ndarray]:
    """Fuse N Gaussian estimates via inverse-covariance weighting.

    Returns ``(fused_mean, fused_covariance)``.  With two sources this
    is the classic Kalman update form.
    """
    if len(means) == 0:
        raise ValueError("need at least one estimate")
    dim = np.asarray(means[0], dtype=float).shape[0]
    means = [np.asarray(m, dtype=float).reshape(dim, 1) for m in means]
    covs = [np.asarray(c, dtype=float).reshape(dim, dim) for c in covariances]

    inv_sum = np.zeros((dim, dim))
    info_sum = np.zeros((dim, 1))
    for mean, cov in zip(means, covs):
        inv = np.linalg.inv(cov)
        inv_sum += inv
        info_sum += inv @ mean
    fused_cov = np.linalg.inv(inv_sum)
    fused_mean = fused_cov @ info_sum
    return fused_mean.flatten(), fused_cov


class SensorFusion:
    """Fuses position estimates from any number of named sensors.

    Each sensor reports an (x, y) mean and a 2x2 covariance; the fused
    output is the inverse-covariance weighted combination of all live
    (non-expired) sensors.
    """

    def __init__(self, sensor_timeout: float = 1.0):
        self.sensor_timeout = sensor_timeout
        self._sensors: Dict[str, Tuple[np.ndarray, np.ndarray, float]] = {}

    def update(self, sensor: str, x: float, y: float,
               covariance: Optional[np.ndarray] = None,
               sigma: float = 0.1, timestamp: Optional[float] = None
               ) -> None:
        """Register a position reading from ``sensor``."""
        if covariance is None:
            covariance = (sigma ** 2) * np.eye(2)
        covariance = np.asarray(covariance, dtype=float)
        if covariance.shape != (2, 2):
            covariance = np.eye(2) * float(np.mean(np.abs(covariance)))
        import time
        self._sensors[sensor] = (np.array([x, y]), covariance,
                                 timestamp if timestamp is not None else time.time())

    def expire(self, sensor: str) -> None:
        self._sensors.pop(sensor, None)

    def fused_position(self, now: Optional[float] = None,
                       confidence: float = 1.0) -> Tuple[Point2D, np.ndarray]:
        """Fuse all live sensors; returns ``(point, 2x2 covariance)``.

        ``confidence`` in [0, 1] inflates the fused covariance when the
        inputs are stale (a crude staleness penalty).
        """
        import time
        now = now if now is not None else time.time()
        live = [(m, c) for m, c, t in self._sensors.values()
                if now - t <= self.sensor_timeout]
        if not live:
            raise RuntimeError("no live sensors to fuse")
        fused_mean, fused_cov = fuse_gaussians([m for m, _ in live],
                                               [c for _, c in live])
        fused_cov = fused_cov / max(confidence, 1e-3)
        return Point2D(float(fused_mean[0]), float(fused_mean[1])), fused_cov

    def active_sensors(self, now: Optional[float] = None) -> List[str]:
        import time
        now = now if now is not None else time.time()
        return sorted(name for name, (_, _, t) in self._sensors.items()
                      if now - t <= self.sensor_timeout)


class ComplementaryFilter:
    """Orientation fusion: gyro integration corrected by absolute heading.

    ``filtered = alpha * gyro_prediction + (1 - alpha) * absolute`` with
    the blending done on the angle circle to avoid wrap issues.
    """

    def __init__(self, initial_heading: float = 0.0, alpha: float = 0.95):
        if not 0.0 < alpha < 1.0:
            raise ValueError("alpha must be in (0, 1)")
        self.alpha = alpha
        self.heading = normalize_angle(initial_heading)

    def update_gyro(self, gyro_z: float, dt: float) -> float:
        """High-rate propagation from the yaw-rate gyro."""
        if dt <= 0.0:
            return self.heading
        self.heading = normalize_angle(self.heading + gyro_z * dt)
        return self.heading

    def update_absolute(self, absolute_heading: float) -> float:
        """Low-rate correction from magnetometer / vision / GPS course."""
        correction = normalize_angle(absolute_heading - self.heading)
        self.heading = normalize_angle(
            self.heading + (1.0 - self.alpha) * correction)
        return self.heading

    def reset(self, heading: float = 0.0) -> None:
        self.heading = normalize_angle(heading)
