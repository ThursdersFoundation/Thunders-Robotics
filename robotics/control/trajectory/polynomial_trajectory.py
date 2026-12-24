"""Polynomial trajectory segments: cubic, quintic, minimum jerk."""
from __future__ import annotations

import numpy as np


def cubic_coefficients(p0, v0, p1, v1, T):
    """Cubic s(t) = a0 + a1 t + a2 t^2 + a3 t^3 matching BCs on (p, v)."""
    if T <= 0:
        raise ValueError("duration must be positive")
    a0 = float(p0)
    a1 = float(v0)
    a2 = (3.0 * (float(p1) - a0) - (2.0 * float(v0) + float(v1)) * T) / T ** 2
    a3 = (float(v1) - a1 - 2.0 * a2 * T) / (3.0 * T ** 2)
    return np.array([a0, a1, a2, a3])


def quintic_coefficients(p0, v0, a0, p1, v1, a1, T):
    """Quintic coefficients matching position/velocity/acceleration BCs."""
    if T <= 0:
        raise ValueError("duration must be positive")
    A = np.array([
        [1, 0, 0, 0, 0, 0],
        [0, 1, 0, 0, 0, 0],
        [0, 0, 2, 0, 0, 0],
        [1, T, T ** 2, T ** 3, T ** 4, T ** 5],
        [0, 1, 2 * T, 3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
        [0, 0, 2, 6 * T, 12 * T ** 2, 20 * T ** 3],
    ], dtype=float)
    b = np.array([p0, v0, a0, p1, v1, a1], dtype=float)
    return np.linalg.solve(A, b)


def min_jerk(p0, p1, T, t):
    """Zero-endpoint-derivative minimum-jerk interpolation value at t."""
    if T <= 0:
        raise ValueError("duration must be positive")
    tau = float(np.clip(t / T, 0.0, 1.0))
    h = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
    return float(p0) + (float(p1) - float(p0)) * h


def eval_polynomial(coeffs, t):
    """Position of the polynomial at time t."""
    coeffs = np.asarray(coeffs, dtype=float)
    return float(sum(c * t ** i for i, c in enumerate(coeffs)))


def eval_polynomial_derivative(coeffs, t, order=1):
    """n-th derivative of the polynomial at time t."""
    coeffs = np.asarray(coeffs, dtype=float)
    for _ in range(int(order)):
        if len(coeffs) <= 1:
            coeffs = np.array([0.0])
            break
        coeffs = np.array([i * coeffs[i] for i in range(1, len(coeffs))])
    return eval_polynomial(coeffs, t)


class PolynomialTrajectory:
    """Single-axis polynomial segment with sampling."""

    def __init__(self, coeffs, duration):
        self.coeffs = np.asarray(coeffs, dtype=float)
        if duration <= 0:
            raise ValueError("duration must be positive")
        self.duration = float(duration)

    def sample(self, t):
        """(position, velocity, acceleration) at t (clipped to the segment)."""
        t = float(np.clip(t, 0.0, self.duration))
        return (eval_polynomial(self.coeffs, t),
                eval_polynomial_derivative(self.coeffs, t, 1),
                eval_polynomial_derivative(self.coeffs, t, 2))
