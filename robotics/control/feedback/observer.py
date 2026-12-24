"""Luenberger state observer with dual pole placement."""
from __future__ import annotations

import numpy as np

from robotics.control.feedback.state_feedback import ackermann_poles


def observer_gain(A, C, poles):
    """Observer gain L placing the error poles via duality (K of A', C')."""
    A = np.asarray(A, dtype=float)
    C = np.asarray(C, dtype=float)
    K = ackermann_poles(A.T, C.T, poles)
    return K.T


class LuenbergerObserver:
    """Discrete observer: xhat' = xhat + dt (A xhat + B u + L (y - C xhat))."""

    def __init__(self, A, B, C, poles, dt=0.01, x0=None):
        self.A = np.asarray(A, dtype=float)
        self.B = np.asarray(B, dtype=float)
        self.C = np.asarray(C, dtype=float)
        self.dt = float(dt)
        self.L = observer_gain(A, C, poles)
        n = self.A.shape[0]
        self.x_hat = (np.zeros(n) if x0 is None
                      else np.asarray(x0, dtype=float).ravel().copy())

    def step(self, u, y):
        """One observation update; returns x_hat."""
        innovation = np.asarray(y, dtype=float).ravel() - self.C @ self.x_hat
        x_dot = self.A @ self.x_hat + self.B @ np.asarray(u, float).ravel() \
            + self.L @ innovation
        self.x_hat = self.x_hat + self.dt * x_dot
        return self.x_hat.copy()
