"""Rotation matrices: axis-angle, RPY, log map, interpolation."""
from __future__ import annotations

import numpy as np

from robotics.common.math.linear_algebra import skew, skew_inverse
from robotics.kinematics.transformations.quaternion import (
    from_rotation_matrix as _quat_from_matrix,
    slerp as _quat_slerp,
    to_rotation_matrix as _quat_to_matrix,
)


def from_axis_angle(axis, angle):
    """Rodrigues formula: rotation of ``angle`` rad about unit ``axis``."""
    k = np.asarray(axis, dtype=float).ravel()
    n = np.linalg.norm(k)
    if n < 1e-12:
        return np.eye(3)
    k = k / n
    K = skew(k)
    return np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * (K @ K)


def to_axis_angle(R):
    """SO(3) -> (unit axis, angle). Handles the 0 and pi singular cases."""
    R = np.asarray(R, dtype=float)
    cos_theta = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    theta = float(np.arccos(cos_theta))
    if theta < 1e-8:
        return np.array([1.0, 0.0, 0.0]), 0.0
    if abs(np.pi - theta) < 1e-6:
        # near pi: use the symmetric part, axis from the dominant diagonal
        A = (R + np.eye(3)) / 2.0
        axis = np.sqrt(np.clip(np.diag(A), 0.0, 1.0))
        k = int(np.argmax(axis))
        axis = np.zeros(3)
        axis[k] = 1.0
        sign = 1.0 if R[k, (k + 1) % 3] + R[(k + 1) % 3, k] > 0 else -1.0
        return axis * sign, theta
    axis = skew_inverse(R - R.T) / (2.0 * np.sin(theta))
    return axis / np.linalg.norm(axis), theta


def from_rpy(roll, pitch, yaw):
    """ZYX intrinsic (yaw-pitch-roll) convention: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return (rotation_z(yaw) @ rotation_y(pitch)) @ rotation_x(roll)


def to_rpy(R):
    """Inverse of ``from_rpy``; returns (roll, pitch, yaw). ZYX extraction."""
    R = np.asarray(R, dtype=float)
    roll = float(np.arctan2(R[2, 1], R[2, 2]))
    pitch = float(np.arctan2(-R[2, 0], np.hypot(R[2, 1], R[2, 2])))
    yaw = float(np.arctan2(R[1, 0], R[0, 0]))
    return roll, pitch, yaw


def rotation_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rotation_y(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rotation_x(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotation_vector(R):
    """Log map: axis * angle vector (so(3) -> R^3), zero for R = I."""
    axis, angle = to_axis_angle(R)
    return axis * angle


def angle_between(R0, R1):
    """Geodesic distance between two rotations (rad)."""
    return float(np.linalg.norm(rotation_vector(R1 @ R0.T)))


def interpolate(R0, R1, t):
    """Spherical interpolation between two rotations (t in [0, 1])."""
    if not 0.0 <= t <= 1.0:
        raise ValueError("interpolation factor t must be within [0, 1]")
    q0 = _quat_from_matrix(R0)
    q1 = _quat_from_matrix(R1)
    return _quat_to_matrix(_quat_slerp(q0, q1, t))
