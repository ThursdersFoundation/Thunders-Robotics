"""Geometric Jacobian of a DH serial chain (revolute joints)."""
from __future__ import annotations

import numpy as np

from robotics.kinematics.forward.forward_kinematics import forward_kinematics
from robotics.common.math.numerical_methods import finite_difference_jacobian
from robotics.common.math.linear_algebra import skew_inverse


def geometric_jacobian(links, q):
    """6 x n geometric Jacobian ``[Jv; Jw]`` for an all-revolute chain.

    Column i uses the axis ``z_{i-1}`` and origin ``p_{i-1}`` of the frame
    before joint i:
    ``Jv_i = z_{i-1} x (p_ee - p_{i-1})``, ``Jw_i = z_{i-1}``.
    """
    Ts = forward_kinematics(links, q)
    p_ee = Ts[-1][:3, 3]
    frames = [np.eye(4)] + Ts[:-1]          # T_00, T_01, ..., T_0,n-1
    n = len(links)
    J = np.zeros((6, n))
    for i in range(n):
        z = frames[i][:3, 2]
        p = frames[i][:3, 3]
        J[:3, i] = np.cross(z, p_ee - p)
        J[3:, i] = z
    return J


def numerical_jacobian(links, q, eps=1e-6):
    """Finite-difference Jacobian used to validate the geometric one.

    The angular rows differentiate the log map, so they are frame-consistent
    with ``geometric_jacobian`` up to O(eps).
    """
    q = np.asarray(q, dtype=float)

    def position(x):
        return forward_kinematics(links, x)[-1][:3, 3]

    def rotvec(x):
        # small-angle log: D = R(x) R0^T = exp([dtheta]x), so
        # D - D^T = 2 [dtheta]x  ->  0.5 * skew_inverse(D - D^T) = dtheta
        R_x = forward_kinematics(links, x)[-1][:3, :3]
        R0 = forward_kinematics(links, q)[-1][:3, :3]
        D = R_x @ R0.T
        return 0.5 * skew_inverse(D - D.T)

    J = np.zeros((6, q.size))
    J[:3] = finite_difference_jacobian(position, q, eps)
    J[3:] = finite_difference_jacobian(rotvec, q, eps)
    return J


def manipulability(J):
    """Yoshikawa manipulability index sqrt(det(J J^T))."""
    JJt = np.asarray(J, dtype=float) @ np.asarray(J, dtype=float).T
    return float(np.sqrt(max(np.linalg.det(JJt), 0.0)))


def condition_number(J):
    """Condition number of the Jacobian (large near singularities)."""
    return float(np.linalg.cond(np.asarray(J, dtype=float)))
