"""Monte-Carlo localization (particle filter).

Particles sample the robot pose distribution; they are propagated with
the unicycle motion model plus noise and re-weighted from position fixes
or range/bearing landmark measurements.  Low-variance resampling keeps
the particle set healthy (triggered via the effective sample size).

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

import numpy as np

from .coordinate_transform import normalize_angle
from .pose_estimator import Pose, Point2D


class ParticleFilter:
    """Particle-based pose estimator (MCL) for a planar robot.

    Parameters
    ----------
    num_particles:
        Size of the particle set.
    motion_noise:
        (sigma_v, sigma_w, sigma_theta) per-unit motion noise.
    seed:
        Seed for the internal RNG (reproducible runs).
    """

    def __init__(self, num_particles: int = 500,
                 motion_noise: Sequence[float] = (0.05, 0.05, 0.02),
                 resample_threshold: float = 0.5,
                 seed: Optional[int] = None):
        if num_particles <= 0:
            raise ValueError("num_particles must be positive")
        self.num_particles = num_particles
        self.sigma_v, self.sigma_w, self.sigma_theta = motion_noise
        self.resample_threshold = resample_threshold
        self._rng = np.random.default_rng(seed)
        self.particles = np.zeros((num_particles, 3))  # x, y, theta
        self.weights = np.full(num_particles, 1.0 / num_particles)
        self._initialised = False

    # ------------------------------------------------------------------ #
    # Initialisation
    # ------------------------------------------------------------------ #
    def initialize_around(self, pose: Pose, xy_std: float = 0.2,
                          theta_std: float = 0.1) -> None:
        """Initial spread: Gaussian cloud around a known starting pose."""
        self.particles = np.column_stack([
            pose.x + self._rng.normal(0.0, xy_std, self.num_particles),
            pose.y + self._rng.normal(0.0, xy_std, self.num_particles),
            self._rng.normal(pose.theta, theta_std, self.num_particles),
        ])
        self._normalize_weights()
        self._initialised = True

    def initialize_uniform(self, x_range, y_range) -> None:
        """Global localization: uniform spread over a rectangular area."""
        self.particles = np.column_stack([
            self._rng.uniform(x_range[0], x_range[1], self.num_particles),
            self._rng.uniform(y_range[0], y_range[1], self.num_particles),
            self._rng.uniform(-math.pi, math.pi, self.num_particles),
        ])
        self._normalize_weights()
        self._initialised = True

    @property
    def initialised(self) -> bool:
        return self._initialised

    # ------------------------------------------------------------------ #
    # Propagation
    # ------------------------------------------------------------------ #
    def predict(self, v: float, w: float, dt: float) -> None:
        """Move every particle with the unicycle model plus noise."""
        if not self._initialised:
            raise RuntimeError("particle filter not initialised")
        n = self.num_particles
        v_noisy = v + self._rng.normal(0.0, self.sigma_v * max(abs(v), 0.1) * math.sqrt(dt), n)
        w_noisy = w + self._rng.normal(0.0, self.sigma_w * max(abs(w), 0.1) * math.sqrt(dt), n)
        straight = np.abs(w_noisy) < 1e-6
        th = self.particles[:, 2]

        x_new = self.particles[:, 0].copy()
        y_new = self.particles[:, 1].copy()
        th_new = th + w_noisy * dt

        # Curved branches
        with np.errstate(divide="ignore", invalid="ignore"):
            ratio = np.where(np.abs(w_noisy) < 1e-6, 0.0, v_noisy / np.where(np.abs(w_noisy) < 1e-6, 1.0, w_noisy))
        curved = ~straight
        if np.any(curved):
            x_new[curved] = (self.particles[curved, 0]
                             + ratio[curved] * (np.sin(th_new[curved]) - np.sin(th[curved])))
            y_new[curved] = (self.particles[curved, 1]
                             - ratio[curved] * (np.cos(th_new[curved]) - np.cos(th[curved])))
        # Straight branches
        if np.any(straight):
            x_new[straight] = self.particles[straight, 0] + v_noisy[straight] * dt * np.cos(th[straight])
            y_new[straight] = self.particles[straight, 1] + v_noisy[straight] * dt * np.sin(th[straight])

        # Pure heading noise (accounts for wheel slip etc.)
        th_new = th_new + self._rng.normal(0.0, self.sigma_theta * math.sqrt(dt), n)

        self.particles = np.column_stack([x_new, y_new,
                                          np.mod(th_new + math.pi, 2 * math.pi) - math.pi])

    # ------------------------------------------------------------------ #
    # Weighting
    # ------------------------------------------------------------------ #
    def update_with_position(self, x: float, y: float,
                             sigma: float = 0.2) -> None:
        """Position fix: Gaussian likelihood on (x, y)."""
        dx = self.particles[:, 0] - x
        dy = self.particles[:, 1] - y
        d2 = dx * dx + dy * dy
        log_like = -0.5 * d2 / (sigma ** 2)
        log_like -= np.max(log_like)  # numerical stability
        self.weights = self.weights * np.exp(log_like)
        self._normalize_weights()

    def update_with_landmarks(
            self, observations: Sequence[Tuple[float, float, Tuple[float, float]]],
            sigma_range: float = 0.15, sigma_bearing: float = 0.08) -> None:
        """Landmark updates.

        ``observations`` is a list of ``(range, bearing, (mx, my))``
        tuples for landmarks with known world coordinates.
        """
        if not observations:
            return
        log_like = np.zeros(self.num_particles)
        px, py, th = self.particles[:, 0], self.particles[:, 1], self.particles[:, 2]
        for rng_meas, brg_meas, (mx, my) in observations:
            dx = mx - px
            dy = my - py
            pred_range = np.hypot(dx, dy)
            pred_bearing = np.arctan2(dy, dx) - th
            r_err = rng_meas - pred_range
            b_err = np.mod(brg_meas - pred_bearing + math.pi, 2 * math.pi) - math.pi
            log_like += (-0.5 * (r_err / sigma_range) ** 2
                         - 0.5 * (b_err / sigma_bearing) ** 2)
        log_like -= np.max(log_like)
        self.weights = self.weights * np.exp(log_like)
        self._normalize_weights()

    def _normalize_weights(self) -> None:
        total = float(np.sum(self.weights))
        if total <= 0.0 or not np.isfinite(total):
            self.weights = np.full(self.num_particles, 1.0 / self.num_particles)
        else:
            self.weights = self.weights / total

    # ------------------------------------------------------------------ #
    # Resampling & estimation
    # ------------------------------------------------------------------ #
    def effective_sample_size(self) -> float:
        """Neff = 1 / sum(weights^2); low values mean degeneracy."""
        return 1.0 / float(np.sum(self.weights ** 2))

    def resample(self) -> None:
        """Low-variance (systematic) resampling."""
        positions = (self._rng.random() + np.arange(self.num_particles)) / self.num_particles
        cumulative = np.cumsum(self.weights)
        cumulative[-1] = 1.0  # guard against fp round-off
        indices = np.searchsorted(cumulative, positions)
        self.particles = self.particles[indices].copy()
        self.weights = np.full(self.num_particles, 1.0 / self.num_particles)

    def _maybe_resample(self) -> None:
        if self.effective_sample_size() < self.resample_threshold * self.num_particles:
            self.resample()

    def estimate_pose(self, resample: bool = True) -> Pose:
        """Weighted mean pose (circular mean for the heading)."""
        if resample:
            self._maybe_resample()
        mean_x = float(np.sum(self.weights * self.particles[:, 0]))
        mean_y = float(np.sum(self.weights * self.particles[:, 1]))
        angles = self.particles[:, 2]
        mean_sin = float(np.sum(self.weights * np.sin(angles)))
        mean_cos = float(np.sum(self.weights * np.cos(angles)))
        return Pose(mean_x, mean_y, math.atan2(mean_sin, mean_cos))

    def best_particle(self) -> Pose:
        idx = int(np.argmax(self.weights))
        x, y, th = self.particles[idx]
        return Pose(float(x), float(y), normalize_angle(float(th)))

    def spread(self) -> Tuple[float, float]:
        """Weighted std of (x, y) - estimate of filter confidence."""
        mean = self.estimate_pose(resample=False)
        var_x = float(np.sum(self.weights * (self.particles[:, 0] - mean.x) ** 2))
        var_y = float(np.sum(self.weights * (self.particles[:, 1] - mean.y) ** 2))
        return (math.sqrt(var_x), math.sqrt(var_y))
