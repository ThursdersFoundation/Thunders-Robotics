"""Command limiting: clamping, rate limits, jerk-aware profiles."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from robotics.common.utilities.validation import require_positive


@dataclass
class ControlLimits:
    """Platform limits used by the validation / safety layers."""

    v_max: float = 0.8            # m/s
    omega_max: float = 1.5        # rad/s
    a_max: float = 1.2            # m/s^2
    wheel_speed_max: float = 15.0  # rad/s
    extra: dict = field(default_factory=dict)

    def __post_init__(self):
        for name in ("v_max", "omega_max", "a_max", "wheel_speed_max"):
            require_positive(getattr(self, name), name)


def clamp_value(value, lo, hi):
    """Scalar clamp with lo <= value <= hi."""
    if lo > hi:
        raise ValueError("clamp bounds inverted")
    return float(min(max(float(value), lo), hi))


def rate_limit_vector(current, target, max_rate, dt):
    """Limit the euclidean step of a vector command to max_rate * dt."""
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    max_step = require_positive(max_rate, "max_rate") * float(dt)
    delta = target - current
    norm = float(np.linalg.norm(delta))
    if norm <= max_step:
        return target.copy()
    return current + delta * (max_step / norm)


class RateLimiter:
    """Stateful scalar slew limiter (per control cycle)."""

    def __init__(self, max_rate, initial=0.0):
        self.max_rate = require_positive(max_rate, "max_rate")
        self.value = float(initial)

    def step(self, target, dt):
        """Advance one dt towards target obeying the rate limit."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        max_step = self.max_rate * dt
        delta = float(target) - self.value
        self.value += float(np.clip(delta, -max_step, max_step))
        return self.value

    def reset(self, value=0.0):
        self.value = float(value)
