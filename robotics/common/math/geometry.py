"""2D geometry helpers used by the navigation and control modules."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def wrap_angle(angle):
    """Wrap angle(s) (rad) to (-pi, pi]; accepts scalars and arrays."""
    value = np.asarray(angle, dtype=float)
    wrapped = (value + np.pi) % (2.0 * np.pi) - np.pi
    if wrapped.ndim == 0:
        return float(wrapped)
    return wrapped


@dataclass
class Pose2D:
    """Planar pose: position (x, y) and heading theta (rad)."""

    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    def to_matrix(self):
        """Homogeneous 3x3 matrix of the pose."""
        c, s = np.cos(self.theta), np.sin(self.theta)
        return np.array([[c, -s, self.x], [s, c, self.y], [0.0, 0.0, 1.0]])

    @classmethod
    def from_matrix(cls, T):
        """Build a Pose2D from a 3x3 homogeneous matrix."""
        T = np.asarray(T, dtype=float)
        return cls(x=float(T[0, 2]), y=float(T[1, 2]),
                   theta=float(np.arctan2(T[1, 0], T[0, 0])))

    def transform_point(self, point):
        """Transform a 2D point expressed in this frame to the parent frame."""
        point = np.asarray(point, dtype=float)
        c, s = np.cos(self.theta), np.sin(self.theta)
        return np.array([
            self.x + c * point[0] - s * point[1],
            self.y + s * point[0] + c * point[1],
        ])

    def as_array(self):
        return np.array([self.x, self.y, self.theta])


def distance(p1, p2):
    """Euclidean distance between two 2D points."""
    return float(np.linalg.norm(np.asarray(p1, dtype=float)
                                - np.asarray(p2, dtype=float)))


def distance_point_segment(p, a, b):
    """Distance from point p to the closed segment [a, b] and the closest point."""
    p = np.asarray(p, dtype=float)
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    ab = b - a
    denom = ab @ ab
    if denom < 1e-12:
        return distance(p, a), a.copy()
    t = float(np.clip((p - a) @ ab / denom, 0.0, 1.0))
    closest = a + t * ab
    return distance(p, closest), closest


def angle_between(v1, v2):
    """Signed-free angle (rad) between two 2D/3D vectors."""
    v1 = np.asarray(v1, dtype=float)
    v2 = np.asarray(v2, dtype=float)
    n = np.linalg.norm(v1) * np.linalg.norm(v2)
    if n < 1e-12:
        return 0.0
    return float(np.arccos(np.clip(v1 @ v2 / n, -1.0, 1.0)))


def path_length(points):
    """Total length of a polyline (n x 2 array of points)."""
    points = np.asarray(points, dtype=float)
    if len(points) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(points, axis=0), axis=1)))


def nearest_point_on_path(points, p):
    """Closest point on a polyline; returns (index_of_segment_start, point, dist)."""
    points = np.asarray(points, dtype=float)
    best = (0, points[0].copy(), float("inf"))
    for i in range(len(points) - 1):
        d, closest = distance_point_segment(p, points[i], points[i + 1])
        if d < best[2]:
            best = (i, closest, d)
    return best


def resample_path(points, spacing):
    """Resample a polyline into points roughly ``spacing`` metres apart."""
    points = np.asarray(points, dtype=float)
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(2, int(np.ceil(cum[-1] / spacing)) + 1)
    targets = np.linspace(0.0, cum[-1], n)
    out = np.column_stack([np.interp(targets, cum, points[:, 0]),
                           np.interp(targets, cum, points[:, 1])])
    return out
