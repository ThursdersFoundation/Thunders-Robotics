"""Input validation helpers raising descriptive ValueErrors."""
from __future__ import annotations

import numpy as np


def require_shape(array, shape, name="array"):
    """Raise ValueError when ``array`` does not have exactly ``shape``."""
    array = np.asarray(array)
    if array.shape != tuple(shape):
        raise ValueError(
            f"{name}: expected shape {tuple(shape)}, got {array.shape}")
    return array


def require_finite(array, name="array"):
    """Raise ValueError when ``array`` contains NaN or Inf entries."""
    array = np.asarray(array, dtype=float)
    if not np.all(np.isfinite(array)):
        bad = int(np.size(array) - np.isfinite(array).sum())
        raise ValueError(f"{name}: contains {bad} non-finite entries")
    return array


def require_in_range(value, lo, hi, name="value"):
    """Raise ValueError unless lo <= value <= hi."""
    value = float(value)
    if not (lo <= value <= hi):
        raise ValueError(f"{name}: {value} outside allowed range [{lo}, {hi}]")
    return value


def require_positive(value, name="value"):
    """Raise ValueError unless value > 0."""
    value = float(value)
    if value <= 0.0:
        raise ValueError(f"{name}: must be strictly positive, got {value}")
    return value


def is_valid_twist(v, omega, v_limit, omega_limit):
    """True when a (v, omega) command is finite and inside the actuator limits."""
    try:
        require_finite([v, omega], "twist")
        require_in_range(abs(float(v)), 0.0, v_limit, "linear speed")
        require_in_range(abs(float(omega)), 0.0, omega_limit, "angular speed")
        return True
    except ValueError:
        return False
