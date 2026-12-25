"""Euler-angle conventions: ZYX (RPY) rates and ZYZ extraction."""
from __future__ import annotations

import numpy as np

from robotics.kinematics.transformations.rotation_matrix import from_rpy, to_rpy

__all__ = ["rpy_from_matrix", "matrix_from_rpy", "body_rates_to_rpy_rates",
           "rpy_rates_to_body_rates", "zyz_from_matrix", "matrix_from_zyz"]


def rpy_from_matrix(R):
    """(roll, pitch, yaw) from a rotation matrix (ZYX intrinsic)."""
    return to_rpy(R)


def matrix_from_rpy(roll, pitch, yaw):
    """Rotation matrix from (roll, pitch, yaw), ZYX intrinsic convention."""
    return from_rpy(roll, pitch, yaw)


def _zyx_rate_matrix(roll, pitch):
    """M: euler rates = M @ body rates for the ZYX (RPY) convention.

    ``M = [[1, sinR tanP, cosR tanP], [0, cosR, -sinR], [0, sinR/cosP, cosR/cosP]]``
    raises near gimbal lock (pitch within 1e-6 rad of +/-90 deg).
    """
    sr, cr = np.sin(roll), np.cos(roll)
    cp = np.cos(pitch)
    if abs(cp) < 1e-6:
        raise ValueError("gimbal lock: pitch within 1e-6 rad of +/-90 deg")
    tp = np.tan(pitch)
    return np.array([
        [1.0, sr * tp, cr * tp],
        [0.0, cr, -sr],
        [0.0, sr / cp, cr / cp],
    ])


def body_rates_to_rpy_rates(roll, pitch, omega_body):
    """Body angular velocity -> Euler angle rates (raises near gimbal lock)."""
    M = _zyx_rate_matrix(roll, pitch)
    return M @ np.asarray(omega_body, dtype=float).ravel()


def rpy_rates_to_body_rates(roll, pitch, rpy_rates):
    """Euler angle rates -> body angular velocity."""
    M = _zyx_rate_matrix(roll, pitch)
    return np.linalg.solve(M, np.asarray(rpy_rates, dtype=float).ravel())


def zyz_from_matrix(R):
    """ZYZ Euler angles (a, b, c) with R = Rz(a) Ry(b) Rz(c), b in [0, pi]."""
    R = np.asarray(R, dtype=float)
    sb = np.hypot(R[0, 2], R[1, 2])
    if sb < 1e-10:
        # b ~ 0 or pi: only a +/- c is defined; pick c = 0
        b = 0.0 if R[2, 2] > 0 else np.pi
        return float(np.arctan2(R[1, 0], R[0, 0])), float(b), 0.0
    b = float(np.arctan2(sb, R[2, 2]))
    a = float(np.arctan2(R[1, 2], R[0, 2]))
    c = float(np.arctan2(R[2, 1], -R[2, 0]))
    return a, b, c


def matrix_from_zyz(a, b, c):
    """Rotation matrix from ZYZ angles: Rz(a) Ry(b) Rz(c)."""
    ca, sa = np.cos(a), np.sin(a)
    cb, sb = np.cos(b), np.sin(b)
    cc, sc = np.cos(c), np.sin(c)
    return np.array([
        [ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
        [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
        [-sb * cc, sb * sc, cb],
    ])
