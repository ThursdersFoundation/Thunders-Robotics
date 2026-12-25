"""Damped pseudo-inverse of the Jacobian and joint-velocity resolution."""
from __future__ import annotations

import numpy as np


def damped_pseudo_inverse(J, damping=0.01):
    """J^+ = J^T (J J^T + lambda^2 I)^-1 (Singh-Kaplan / DLS form)."""
    J = np.asarray(J, dtype=float)
    lam2 = damping ** 2
    return J.T @ np.linalg.inv(J @ J.T + lam2 * np.eye(J.shape[0]))


def solve_joint_velocities(J, twist, damping=0.01):
    """Joint velocities reproducing the 6-vector twist near singularities."""
    twist = np.asarray(twist, dtype=float).ravel()
    return damped_pseudo_inverse(J, damping) @ twist


def task_priority_stack(J_primary, J_secondary, xdot_primary, xdot_secondary,
                        damping=0.01):
    """Two-task velocity resolution: secondary task projected in the nullspace.

    ``qdot = J1^+ v1 + (I - J1^+ J1) J2^+ v2``.
    """
    n = J_primary.shape[1]
    J1_pinv = damped_pseudo_inverse(J_primary, damping)
    qdot_primary = J1_pinv @ np.asarray(xdot_primary, dtype=float).ravel()
    N = np.eye(n) - J1_pinv @ np.asarray(J_primary, dtype=float)
    J2_pinv = damped_pseudo_inverse(J_secondary, damping)
    qdot_secondary = N @ (J2_pinv @ np.asarray(xdot_secondary, dtype=float).ravel())
    return qdot_primary + qdot_secondary
