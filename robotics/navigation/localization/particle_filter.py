"""Generic particle filter with systematic resampling."""
from __future__ import annotations

import numpy as np


def systematic_resample(weights, rng):
    """Systematic resampling; returns the selected particle indices."""
    weights = np.asarray(weights, dtype=float)
    total = weights.sum()
    if total <= 0 or not np.isfinite(total):
        raise ValueError("weights must be positive and finite")
    normalized = weights / total
    n = len(normalized)
    positions = (rng.random() + np.arange(n)) / n
    cumulative = np.cumsum(normalized)
    return np.searchsorted(cumulative, positions)


class ParticleFilter:
    """Bootstrap particle filter for a generic state vector.

    ``transition_fn(states) -> states'`` is applied vectorised; ``weight_fn``
    maps states to (unnormalised) likelihoods.
    """

    def __init__(self, n_particles, dim, rng=None, seed=None):
        self.n_particles = int(n_particles)
        self.dim = int(dim)
        self.rng = rng if rng is not None else np.random.default_rng(seed)
        self.particles = np.zeros((self.n_particles, self.dim))
        self.weights = np.full(self.n_particles, 1.0 / self.n_particles)

    def initialize(self, init_fn):
        """Draw initial particles with ``init_fn(n) -> (n, dim)``."""
        states = np.asarray(init_fn(self.n_particles), dtype=float)
        if states.shape != (self.n_particles, self.dim):
            raise ValueError("init_fn returned the wrong shape")
        self.particles = states
        self.weights = np.full(self.n_particles, 1.0 / self.n_particles)

    def predict(self, transition_fn, noise_std):
        """Propagate particles through the motion model plus Gaussian noise."""
        states = np.asarray(transition_fn(self.particles), dtype=float)
        noise = self.rng.normal(0.0, np.asarray(noise_std, dtype=float),
                                states.shape)
        self.particles = states + noise

    def update(self, weight_fn):
        """Reweight with ``weight_fn(states) -> (n,)`` likelihoods."""
        w = np.asarray(weight_fn(self.particles), dtype=float).ravel()
        total = w.sum()
        if total <= 0 or not np.isfinite(total):
            self.weights = np.full(self.n_particles, 1.0 / self.n_particles)
        else:
            self.weights = w / total

    def effective_sample_size(self):
        """1 / sum(w^2) - resample when it drops below N/2."""
        return 1.0 / float(np.sum(self.weights ** 2))

    def resample(self):
        """Systematic resampling (resets weights to uniform)."""
        idx = systematic_resample(self.weights, self.rng)
        self.particles = self.particles[idx]
        self.weights = np.full(self.n_particles, 1.0 / self.n_particles)

    def estimate(self):
        """Weighted mean and covariance of the current distribution."""
        mean = np.average(self.particles, weights=self.weights, axis=0)
        centered = self.particles - mean
        cov = (centered * self.weights[:, None]).T @ centered
        return mean, cov
