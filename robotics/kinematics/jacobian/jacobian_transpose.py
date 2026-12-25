"""Jacobian transpose methods: static forces and transpose-based IK steps."""
from __future__ import annotations

import numpy as np


def torque_from_force(J, force):
    """Static joint torques balancing a force applied at the end effector.

    ``force`` may be a 3-vector (pure force at the end-effector origin) or a
    6-vector ``[F; M]`` wrench; the Jacobian rows must match.
    """
    J = np.asarray(J, dtype=float)
    force = np.asarray(force, dtype=float).ravel()
    if force.size not in (3, 6) or force.size > J.shape[0]:
        raise ValueError("force must be a 3-vector or a 6-vector wrench")
    if force.size == 3:
        return J[:3].T @ force
    return J.T @ force


def force_from_torque(J, torque):
    """Minimum-norm end-effector force producing the given joint torques."""
    J = np.asarray(J, dtype=float)
    torque = np.asarray(torque, dtype=float).ravel()
    solution, *_ = np.linalg.lstsq(J.T, torque, rcond=None)
    return solution


def transpose_ik_step(J, error, gain=0.5, max_step=0.5):
    """One Jacobian-transpose IK update: dq = gain * J^T e (rate-limited)."""
    J = np.asarray(J, dtype=float)
    error = np.asarray(error, dtype=float).ravel()
    dq = gain * (J.T @ error)
    norm = np.linalg.norm(dq)
    if norm > max_step:
        dq *= max_step / norm
    return dq
