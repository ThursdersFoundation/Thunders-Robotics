"""Friction models: Stribeck/Coulomb/viscous, rolling resistance, identification."""
from __future__ import annotations

import numpy as np


class CoulombViscous:
    """Coulomb + Stribeck + viscous friction.

    ``tau(v) = sign(v) [Fc + (Fs - Fc) exp(-|v|/vs)] + Fv v``

    ``smooth_eps`` replaces sign(v) by tanh(v / eps) for simulations.
    """

    def __init__(self, coulomb=0.5, static=0.8, stribeck_vel=0.01,
                 viscous=0.05, smooth_eps=0.0):
        if coulomb < 0 or static < coulomb:
            raise ValueError("require 0 <= coulomb <= static")
        self.coulomb = float(coulomb)
        self.static = float(static)
        self.stribeck_vel = float(stribeck_vel)
        self.viscous = float(viscous)
        self.smooth_eps = float(smooth_eps)

    def torque(self, velocity):
        v = float(velocity)
        if self.smooth_eps > 0.0:
            sign = float(np.tanh(v / self.smooth_eps))
        else:
            sign = float(np.sign(v))
        magnitude = self.coulomb + (self.static - self.coulomb) * np.exp(
            -abs(v) / max(self.stribeck_vel, 1e-9))
        return sign * magnitude + self.viscous * v


class RollingResistance:
    """Rolling resistance force = crr * normal load (opposing motion)."""

    def __init__(self, crr=0.02):
        self.crr = float(crr)

    def force(self, normal_load, velocity):
        direction = -1.0 if velocity > 0 else (1.0 if velocity < 0 else 0.0)
        return direction * self.crr * float(normal_load)


def identify_friction_ls(velocities, torques):
    """Least-squares (Coulomb, viscous) fit on [sign(v), v] regressors.

    Returns ``(coulomb, viscous, rmse)``; suitable when Stribeck effects are
    negligible over the sampled speed range.
    """
    v = np.asarray(velocities, dtype=float).ravel()
    tau = np.asarray(torques, dtype=float).ravel()
    A = np.column_stack([np.sign(v), v])
    sol, residuals, *_ = np.linalg.lstsq(A, tau, rcond=None)
    pred = A @ sol
    rmse = float(np.sqrt(np.mean((tau - pred) ** 2)))
    return float(sol[0]), float(sol[1]), rmse
