"""Box constraints for MPC decision vectors."""
from __future__ import annotations

import numpy as np


class BoxConstraints:
    """Element-wise lower/upper bounds on the stacked control sequence."""

    def __init__(self, lower, upper, size):
        lower = np.asarray(lower, dtype=float)
        upper = np.asarray(upper, dtype=float)
        if lower.size == 1:
            lower = np.full(size, float(lower))
        if upper.size == 1:
            upper = np.full(size, float(upper))
        if lower.size != size or upper.size != size:
            raise ValueError("constraint size mismatch")
        if np.any(lower > upper):
            raise ValueError("lower bounds exceed upper bounds")
        self.lower = lower
        self.upper = upper
        self.size = int(size)

    def project(self, x):
        """Clamp x into the box."""
        return np.clip(np.asarray(x, dtype=float), self.lower, self.upper)

    def is_feasible(self, x, tol=1e-9):
        """True when x satisfies all bounds (within tol)."""
        x = np.asarray(x, dtype=float)
        return bool(np.all(x >= self.lower - tol)
                    and np.all(x <= self.upper + tol))

    def violation(self, x):
        """Total squared constraint violation of x."""
        x = np.asarray(x, dtype=float)
        low_viol = np.maximum(0.0, self.lower - x)
        high_viol = np.maximum(0.0, x - self.upper)
        return float(np.sum(low_viol ** 2 + high_viol ** 2))


def constraint_violation(x, constraints):
    """Free function wrapper around :meth:`BoxConstraints.violation`."""
    return constraints.violation(x)
