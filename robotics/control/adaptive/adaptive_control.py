"""Model Reference Adaptive Control (MIT rule) for first-order plants."""
from __future__ import annotations

import numpy as np


class MRACFirstOrder:
    """MRAC for ``x_dot = -a_p x + b_p u`` tracking a reference model
    ``x_m_dot = -a_m x_m + a_m r``.

    Control: ``u = theta_r r + theta_x x``; with ``e = x_m - x`` the MIT-rule
    adaptation is ``theta_r_dot = gamma r e sign(b_p)`` and
    ``theta_x_dot = gamma x e sign(b_p)``. Perfect matching for the default
    plant is ``theta_r* = a_m / b_p`` and ``theta_x* = (a_p - a_m) / b_p``.
    """

    def __init__(self, a_m=2.0, gamma=1.0, theta_r0=1.0, theta_x0=0.0,
                 b_sign=1.0):
        if a_m <= 0:
            raise ValueError("reference model pole a_m must be positive")
        self.a_m = float(a_m)
        self.gamma = float(gamma)
        self.b_sign = 1.0 if float(b_sign) >= 0 else -1.0
        self.theta_r = float(theta_r0)
        self.theta_x = float(theta_x0)
        self.x_model = 0.0
        self.history_error = []

    def reference_model_step(self, r, dt):
        """Advance the internal reference model; returns x_m."""
        self.x_model += dt * (-self.a_m * self.x_model
                              + self.a_m * float(r))
        return self.x_model

    def step(self, r, x_plant, dt):
        """One adaptive control step: returns (u, e) with e = x_m - x."""
        x_m = self.reference_model_step(r, dt)
        e = x_m - float(x_plant)
        self.history_error.append(e)
        u = self.theta_r * float(r) + self.theta_x * float(x_plant)
        # MIT-rule updates (both gains move to reduce the tracking error)
        self.theta_r += self.gamma * float(r) * e * self.b_sign * dt
        self.theta_x += self.gamma * float(x_plant) * e * self.b_sign * dt
        return float(u), e

    def recent_rms_error(self, n=50):
        """RMS of the last n tracking errors (convergence indicator)."""
        if not self.history_error:
            return float("inf")
        tail = self.history_error[-n:]
        return float(np.sqrt(np.mean(np.square(tail))))
