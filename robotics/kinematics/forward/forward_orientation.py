"""Orientation-only forward kinematics helpers."""
from __future__ import annotations

import numpy as np

from robotics.kinematics.forward.forward_kinematics import forward_kinematics
from robotics.kinematics.transformations.rotation_matrix import rotation_vector


def end_effector_orientation(links, q):
    """3x3 rotation of the final frame."""
    T = forward_kinematics(links, q)[-1]
    return T[:3, :3].copy()


def orientation_chain(links, q):
    """Rotations of every frame, list of 3x3 matrices (base frame first)."""
    rots = [np.eye(3)]
    for T in forward_kinematics(links, q):
        rots.append(T[:3, :3].copy())
    return rots


def orientation_error(links, q, R_target):
    """Axis-angle log vector of R_current^T R_target ... see rotation_vector."""
    R_current = end_effector_orientation(links, q)
    return rotation_vector(R_target @ R_current.T)
