"""Monte-Carlo Localization against a ray-cast occupancy grid."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle
from robotics.navigation.mapping.grid_mapping import cast_ray
from robotics.navigation.localization.particle_filter import (
    systematic_resample,
)


class MonteCarloLocalization:
    """Laser-beam MCL: motion model + range-weighted particles."""

    def __init__(self, grid, n_particles=400, motion_std=(0.01, 0.01, 0.02),
                 sensor_std=0.10, z_hit=0.9, z_rand=0.1, max_range=8.0,
                 beam_stride=4, rng=None, seed=None):
        self.grid = grid
        self.n_particles = int(n_particles)
        self.motion_std = np.asarray(motion_std, dtype=float)
        self.sensor_std = float(sensor_std)
        self.z_hit = float(z_hit)
        self.z_rand = float(z_rand)
        self.max_range = float(max_range)
        self.beam_stride = max(1, int(beam_stride))
        self.rng = rng if rng is not None else np.random.default_rng(seed)
        self.particles = np.zeros((self.n_particles, 3))
        self.weights = np.full(self.n_particles, 1.0 / self.n_particles)

    def initialize_uniform(self, margin=0.2):
        """Spread particles uniformly over free cells of the grid."""
        free_cells = []
        for row in range(self.grid.height):
            for col in range(self.grid.width):
                if not self.grid.is_occupied((row, col)):
                    free_cells.append((row, col))
        if not free_cells:
            raise ValueError("grid has no free cells")
        picks = self.rng.integers(0, len(free_cells), self.n_particles)
        for k, cell_idx in enumerate(picks):
            row, col = free_cells[cell_idx]
            wx, wy = self.grid.cell_to_world((row, col))
            jitter = margin * self.grid.resolution
            self.particles[k] = (
                wx + self.rng.uniform(-jitter, jitter),
                wy + self.rng.uniform(-jitter, jitter),
                self.rng.uniform(-np.pi, np.pi))
        self.weights = np.full(self.n_particles, 1.0 / self.n_particles)

    def predict(self, v, omega, dt):
        """Unicycle motion model with additive Gaussian noise."""
        noise = self.rng.normal(0.0, self.motion_std, self.particles.shape)
        theta = self.particles[:, 2]
        self.particles[:, 0] += (v * dt + noise[:, 0]) * np.cos(theta)
        self.particles[:, 1] += (v * dt + noise[:, 1]) * np.sin(theta)
        self.particles[:, 2] = wrap_angle(theta + omega * dt + noise[:, 2])

    def update(self, ranges, angles):
        """Beam-model likelihood over a (sub)set of the latest scan."""
        ranges = np.asarray(ranges, dtype=float).ravel()
        angles = np.asarray(angles, dtype=float).ravel()
        stride = self.beam_stride
        log_w = np.zeros(self.n_particles)
        norm_const = self.z_rand / self.max_range
        for idx in range(0, len(ranges), stride):
            z = float(np.clip(ranges[idx], 0.0, self.max_range))
            ang = float(angles[idx])
            for k in range(self.n_particles):
                x, y, theta = self.particles[k]
                expected = cast_ray(self.grid, x, y,
                                    wrap_angle(theta + ang), self.max_range)
                d = z - expected
                likelihood = (self.z_hit * np.exp(-0.5 * d ** 2
                                                  / self.sensor_std ** 2)
                              + norm_const)
                log_w[k] += np.log(max(likelihood, 1e-12))
        log_w -= log_w.max()
        w = np.exp(log_w)
        total = w.sum()
        self.weights = w / total if total > 0 else np.full(
            self.n_particles, 1.0 / self.n_particles)

    def resample(self):
        """Systematic resampling of the particle set."""
        idx = systematic_resample(self.weights, self.rng)
        self.particles = self.particles[idx]
        self.weights = np.full(self.n_particles, 1.0 / self.n_particles)

    def estimate(self):
        """Weighted pose estimate with circular heading mean."""
        w = self.weights
        mean_x = float(np.average(self.particles[:, 0], weights=w))
        mean_y = float(np.average(self.particles[:, 1], weights=w))
        sin_sum = float(np.sum(w * np.sin(self.particles[:, 2])))
        cos_sum = float(np.sum(w * np.cos(self.particles[:, 2])))
        return mean_x, mean_y, wrap_angle(np.arctan2(sin_sum, cos_sum))
