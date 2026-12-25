"""Joint configuration container with limits, interpolation and distance."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class JointConfig:
    """A snapshot of joint positions (and optional rates) for an n-DoF robot.

    ``positions`` is required; ``velocities`` / ``accelerations`` default to
    zeros of the same length.
    """

    positions: np.ndarray
    velocities: np.ndarray = field(default=None)
    accelerations: np.ndarray = field(default=None)

    def __post_init__(self):
        self.positions = np.asarray(self.positions, dtype=float).ravel().copy()
        n = self.positions.size
        if self.velocities is None:
            self.velocities = np.zeros(n)
        else:
            self.velocities = np.asarray(self.velocities, dtype=float).ravel().copy()
        if self.accelerations is None:
            self.accelerations = np.zeros(n)
        else:
            self.accelerations = np.asarray(self.accelerations, dtype=float).ravel().copy()
        if not (len(self.positions) == len(self.velocities) == len(self.accelerations)):
            raise ValueError("positions, velocities, accelerations length mismatch")

    @classmethod
    def zero(cls, n):
        """All-zero configuration for n joints."""
        return cls(np.zeros(n))

    @classmethod
    def random_within(cls, lower, upper, rng=None):
        """Uniform random configuration inside per-joint limits."""
        rng = rng if rng is not None else np.random.default_rng()
        lower = np.asarray(lower, dtype=float)
        upper = np.asarray(upper, dtype=float)
        return cls(rng.uniform(lower, upper))

    def clamp(self, lower, upper):
        """Clamp positions element-wise into [lower, upper]; returns self."""
        lower = np.asarray(lower, dtype=float)
        upper = np.asarray(upper, dtype=float)
        if np.any(self.positions < lower) or np.any(self.positions > upper):
            raise ValueError("positions violate joint limits after clamp check")
        self.positions = np.clip(self.positions, lower, upper)
        return self

    def with_limits_respected(self, lower, upper):
        """Return a copy clipped into the joint limits."""
        out = self.copy()
        out.positions = np.clip(out.positions,
                                np.asarray(lower, dtype=float),
                                np.asarray(upper, dtype=float))
        return out

    def interpolate(self, other, s):
        """Linear blend towards ``other``; s=0 -> self, s=1 -> other."""
        if not 0.0 <= s <= 1.0:
            raise ValueError("interpolation factor s must be within [0, 1]")
        return JointConfig(
            positions=self.positions + s * (other.positions - self.positions),
            velocities=self.velocities + s * (other.velocities - self.velocities),
            accelerations=self.accelerations + s * (other.accelerations - self.accelerations),
        )

    def distance(self, other):
        """Euclidean distance between position vectors."""
        return float(np.linalg.norm(self.positions - other.positions))

    def as_vector(self):
        """Positions as a fresh 1-D array."""
        return self.positions.copy()

    def copy(self):
        return JointConfig(self.positions.copy(), self.velocities.copy(),
                           self.accelerations.copy())

    def __len__(self):
        return self.positions.size
