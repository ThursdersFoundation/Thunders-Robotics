"""Unit quaternions (w, x, y, z): algebra, conversions, slerp, integration."""
from __future__ import annotations

import numpy as np


def normalize(q):
    """Return q / ||q|| (raises on the zero quaternion)."""
    q = np.asarray(q, dtype=float).ravel()
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("cannot normalize the zero quaternion")
    return q / n


def identity():
    return np.array([1.0, 0.0, 0.0, 0.0])


def multiply(q1, q2):
    """Hamilton product q1 (x) q2, both (w, x, y, z)."""
    w1, x1, y1, z1 = np.asarray(q1, dtype=float)
    w2, x2, y2, z2 = np.asarray(q2, dtype=float)
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ])


def conjugate(q):
    q = np.asarray(q, dtype=float)
    return np.array([q[0], -q[1], -q[2], -q[3]])


def rotate_vector(q, v):
    """Rotate v by the unit quaternion q (q v q*)."""
    v_q = np.concatenate([[0.0], np.asarray(v, dtype=float).ravel()])
    out = multiply(multiply(q, v_q), conjugate(q))
    return out[1:]


def from_axis_angle(axis, angle):
    """Unit quaternion for a rotation of ``angle`` rad about ``axis``."""
    axis = np.asarray(axis, dtype=float).ravel()
    n = np.linalg.norm(axis)
    if n < 1e-12:
        return identity()
    axis = axis / n
    half = 0.5 * angle
    return np.concatenate([[np.cos(half)], np.sin(half) * axis])


def to_axis_angle(q):
    """Unit quaternion -> (unit axis, angle rad)."""
    q = normalize(q)
    if q[0] < 0.0:
        q = -q
    vec_norm = np.linalg.norm(q[1:])
    angle = 2.0 * float(np.arctan2(vec_norm, q[0]))
    if vec_norm < 1e-12:
        return np.array([1.0, 0.0, 0.0]), 0.0
    return q[1:] / vec_norm, angle


def to_rotation_matrix(q):
    """Unit quaternion -> 3x3 rotation matrix."""
    w, x, y, z = normalize(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def from_rotation_matrix(R):
    """3x3 rotation matrix -> unit quaternion (Shepperd's method)."""
    R = np.asarray(R, dtype=float)
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0.0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return normalize(np.array([w, x, y, z]))


def slerp(q0, q1, t):
    """Spherical linear interpolation; shortest path with sign fix."""
    if not 0.0 <= t <= 1.0:
        raise ValueError("slerp parameter t must be within [0, 1]")
    q0 = normalize(q0)
    q1 = normalize(q1)
    dot = float(q0 @ q1)
    if dot < 0.0:  # shortest path
        q1 = -q1
        dot = -dot
    if dot > 0.9995:  # nearly parallel: nlerp is numerically safer
        return normalize(q0 + t * (q1 - q0))
    theta = np.arccos(np.clip(dot, -1.0, 1.0))
    s0 = np.sin((1.0 - t) * theta) / np.sin(theta)
    s1 = np.sin(t * theta) / np.sin(theta)
    return s0 * q0 + s1 * q1


def integrate(q, omega, dt):
    """Advance q by body angular velocity omega (rad/s) over dt."""
    omega = np.asarray(omega, dtype=float).ravel()
    angle = np.linalg.norm(omega) * dt
    if angle < 1e-14:
        return normalize(q)
    dq = from_axis_angle(omega, angle)
    return normalize(multiply(q, dq))
