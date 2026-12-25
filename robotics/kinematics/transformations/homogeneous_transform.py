"""Homogeneous transforms SE(3): composition, inverse, points, wrenches."""
from __future__ import annotations

import numpy as np

from robotics.common.math.linear_algebra import skew
from robotics.kinematics.transformations.rotation_matrix import rotation_vector


def identity():
    return np.eye(4)


def make_transform(R, p):
    """4x4 transform from a 3x3 rotation and a 3-vector translation."""
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, dtype=float)
    T[:3, 3] = np.asarray(p, dtype=float).ravel()
    return T


def translation(T):
    """Translation part of a transform (copy)."""
    return np.asarray(T, dtype=float)[:3, 3].copy()


def rotation(T):
    """Rotation part of a transform (copy)."""
    return np.asarray(T, dtype=float)[:3, :3].copy()


def inverse(T):
    """Exact inverse of a homogeneous transform."""
    T = np.asarray(T, dtype=float)
    R = T[:3, :3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ T[:3, 3]
    return out


def compose(T_ab, T_bc):
    """Compose two transforms (frame a -> b -> c)."""
    return np.asarray(T_ab, dtype=float) @ np.asarray(T_bc, dtype=float)


def apply(T, points):
    """Transform 3D point(s): shape (3,) or (n, 3)."""
    T = np.asarray(T, dtype=float)
    points = np.asarray(points, dtype=float)
    single = points.ndim == 1
    pts = np.atleast_2d(points)
    out = (T[:3, :3] @ pts.T).T + T[:3, 3]
    return out[0] if single else out


def apply_to_pose(T_frame_world, T_pose):
    """Left-multiply a pose (4x4) expressed in the child frame into the parent."""
    return np.asarray(T_frame_world, dtype=float) @ np.asarray(T_pose, dtype=float)


def adjoint(T):
    """6x6 adjoint matrix of a transform: twists between frames.

    With T = (R, p) the twist of the same motion expressed at the new origin is
    ``[omega'; v'] = Ad_T [omega; v]`` with ``Ad_T = [[R, 0], [[p]x R, R]]``.
    """
    T = np.asarray(T, dtype=float)
    R = T[:3, :3]
    p = T[:3, 3]
    Ad = np.zeros((6, 6))
    Ad[:3, :3] = R
    Ad[3:, :3] = skew(p) @ R
    Ad[3:, 3:] = R
    return Ad


def transform_wrench(T_ab, wrench):
    """Wrench (force, torque) at b's origin -> expressed at a's origin.

    ``T_ab`` is the pose of frame b in frame a; ``wrench`` is (F, M) 6-vector.
    """
    T = np.asarray(T_ab, dtype=float)
    R = T[:3, :3]
    p = T[:3, 3]
    wrench = np.asarray(wrench, dtype=float).ravel()
    force_b, torque_b = wrench[:3], wrench[3:]
    force_a = R @ force_b
    torque_a = R @ torque_b + np.cross(p, force_a)
    return np.concatenate([force_a, torque_a])


def pose_error(T_current, T_target):
    """6-vector error [position; rotation vector] driving IK and MPC."""
    T_current = np.asarray(T_current, dtype=float)
    T_target = np.asarray(T_target, dtype=float)
    e_pos = T_target[:3, 3] - T_current[:3, 3]
    e_rot = rotation_vector(T_target[:3, :3] @ T_current[:3, :3].T)
    return np.concatenate([e_pos, e_rot])
