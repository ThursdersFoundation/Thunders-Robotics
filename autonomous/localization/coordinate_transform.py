"""Planar (SE(2)) coordinate transform helpers.

Utilities for rotating, translating and composing 2D poses, converting
between homogeneous matrices and :class:`Pose` objects, and converting
between yaw and quaternion representations (for ROS interop).

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Tuple

import numpy as np

from .pose_estimator import Pose, Point2D


def normalize_angle(angle: float) -> float:
    """Wrap ``angle`` (radians) to the interval [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def angle_difference(target: float, current: float) -> float:
    """Signed shortest rotation that takes ``current`` onto ``target``."""
    return normalize_angle(target - current)


def rotation_matrix_2d(theta: float) -> np.ndarray:
    """2x2 rotation matrix for angle ``theta`` (CCW positive)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def se2_matrix(pose: Pose) -> np.ndarray:
    """3x3 homogeneous transform that maps local -> parent frame."""
    c, s = math.cos(pose.theta), math.sin(pose.theta)
    return np.array([
        [c, -s, pose.x],
        [s,  c, pose.y],
        [0.0, 0.0, 1.0],
    ])


def pose_from_se2(matrix: np.ndarray) -> Pose:
    """Extract a :class:`Pose` from a 3x3 homogeneous transform."""
    matrix = np.asarray(matrix, dtype=float)
    if matrix.shape != (3, 3):
        raise ValueError(f"expected 3x3 matrix, got {matrix.shape}")
    return Pose(x=float(matrix[0, 2]), y=float(matrix[1, 2]),
                theta=math.atan2(float(matrix[1, 0]), float(matrix[0, 0])))


def transform_point(reference: Pose, point: Point2D) -> Point2D:
    """Map ``point`` expressed in ``reference``'s frame to the parent frame."""
    c, s = math.cos(reference.theta), math.sin(reference.theta)
    return Point2D(x=reference.x + c * point.x - s * point.y,
                   y=reference.y + s * point.x + c * point.y)


def inverse_transform_point(reference: Pose, point: Point2D) -> Point2D:
    """Map ``point`` from the parent frame into ``reference``'s frame."""
    dx, dy = point.x - reference.x, point.y - reference.y
    c, s = math.cos(reference.theta), math.sin(reference.theta)
    return Point2D(x=c * dx + s * dy, y=-s * dx + c * dy)


def inverse_pose(pose: Pose) -> Pose:
    """Pose of the parent frame expressed in ``pose``'s frame."""
    c, s = math.cos(pose.theta), math.sin(pose.theta)
    return Pose(x=-(c * pose.x + s * pose.y),
                y=-(-s * pose.x + c * pose.y),
                theta=normalize_angle(-pose.theta))


def compose_poses(base: Pose, offset: Pose) -> Pose:
    """Pose of ``offset`` expressed in ``base``'s frame, in the parent frame.

    Equivalent to ``se2_matrix(base) @ se2_matrix(offset)``.
    """
    point = transform_point(base, Point2D(offset.x, offset.y))
    return Pose(point.x, point.y, normalize_angle(base.theta + offset.theta))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw from a quaternion (z-axis up convention)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(theta: float) -> Tuple[float, float, float, float]:
    """Build the quaternion representing a pure rotation about z."""
    half = 0.5 * theta
    return (0.0, 0.0, math.sin(half), math.cos(half))


def points_to_world(reference: Pose, points_local) -> np.ndarray:
    """Vectorized local->world transform for an (N, 2) array of points."""
    pts = np.asarray(points_local, dtype=float).reshape(-1, 2)
    c, s = math.cos(reference.theta), math.sin(reference.theta)
    rot = np.array([[c, -s], [s, c]])
    return pts @ rot.T + np.array([reference.x, reference.y])


def points_to_local(reference: Pose, points_world) -> np.ndarray:
    """Vectorized world->local transform for an (N, 2) array of points."""
    pts = np.asarray(points_world, dtype=float).reshape(-1, 2)
    c, s = math.cos(reference.theta), math.sin(reference.theta)
    rot = np.array([[c, s], [-s, c]])
    return (pts - np.array([reference.x, reference.y])) @ rot.T
