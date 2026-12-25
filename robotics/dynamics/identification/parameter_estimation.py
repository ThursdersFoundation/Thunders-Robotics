"""Least-squares estimation of friction and inertia parameters."""
from __future__ import annotations

import numpy as np

from robotics.common.math.numerical_methods import least_squares


def estimate_friction_parameters(velocities, torques):
    """Fit tau = Fc * sign(v) + Fv * v; returns (Fc, Fv, rmse, r2)."""
    v = np.asarray(velocities, dtype=float).ravel()
    tau = np.asarray(torques, dtype=float).ravel()
    if len(v) < 2:
        raise ValueError("need at least 2 samples")
    A = np.column_stack([np.sign(v), v])
    theta = least_squares(A, tau, ridge=1e-8)
    pred = A @ theta
    rmse = float(np.sqrt(np.mean((tau - pred) ** 2)))
    ss_res = float(np.sum((tau - pred) ** 2))
    ss_tot = float(np.sum((tau - np.mean(tau)) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
    return float(theta[0]), float(theta[1]), rmse, r2


def estimate_inertia(accelerations, torques, viscous=0.0):
    """Inertia from tau = J * qdd (+ b * qdd_dot ignored); slope fit.

    ``accelerations`` and ``torques`` are matched samples of a clean
    constant-velocity experiment (friction already subtracted via ``viscous``).
    """
    acc = np.asarray(accelerations, dtype=float).ravel()
    tau = np.asarray(torques, dtype=float).ravel()
    A = acc.reshape(-1, 1)
    theta = least_squares(A, tau - viscous * acc, ridge=1e-12)
    return float(theta[0])


def estimate_gravity_offset(torques, configurations, chain):
    """Least-squares scale factor between measured and modelled G(q)."""
    measured = np.asarray(torques, dtype=float).ravel()
    modelled = np.asarray(
        [chain.gravity_vector(q) for q in configurations], dtype=float)
    theta = least_squares(modelled.reshape(-1, 1), measured, ridge=1e-10)
    return float(theta[0])


def fit_statistics(y, y_hat):
    """RMSE and R^2 of a fit."""
    y = np.asarray(y, dtype=float).ravel()
    y_hat = np.asarray(y_hat, dtype=float).ravel()
    rmse = float(np.sqrt(np.mean((y - y_hat) ** 2)))
    ss_res = float(np.sum((y - y_hat) ** 2))
    ss_tot = float(np.sum((y - np.mean(y)) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
    return rmse, r2
