"""Navigation geometry helpers.

Small, dependency-free utilities shared by the path tracker, waypoint
manager and mission manager: angle wrapping, path progress/lookahead
queries and goal-tolerance checks.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

from ..localization.coordinate_transform import (normalize_angle,
                                                 angle_difference)
from ..localization.pose_estimator import Point2D, Pose

__all__ = ["normalize_angle", "angle_difference", "path_length",
           "closest_point_on_path", "lookahead_point", "distance_to_point",
           "reached_position", "reached_pose", "path_bounds"]


def path_length(path: List[Point2D]) -> float:
    """Total polyline length (metres)."""
    return sum(path[i].distance_to(path[i + 1])
               for i in range(len(path) - 1))


def closest_point_on_path(path: List[Point2D], pose: Pose
                          ) -> Tuple[int, Point2D, float]:
    """(index, projected point, distance) of the path point closest to
    ``pose``.  Returns (0, path[0], inf) for empty paths."""
    if not path:
        return 0, Point2D(pose.x, pose.y), math.inf
    best_idx, best_point, best_dist = 0, path[0], math.inf
    for i in range(len(path) - 1):
        seg_a, seg_b = path[i], path[i + 1]
        t = _projection_parameter(pose, seg_a, seg_b)
        t = max(0.0, min(1.0, t))
        point = Point2D(seg_a.x + t * (seg_b.x - seg_a.x),
                        seg_a.y + t * (seg_b.y - seg_a.y))
        dist = math.hypot(point.x - pose.x, point.y - pose.y)
        if dist < best_dist:
            best_idx, best_point, best_dist = i, point, dist
    # Also consider the final vertex alone.
    dist = math.hypot(path[-1].x - pose.x, path[-1].y - pose.y)
    if dist < best_dist:
        best_idx, best_point, best_dist = len(path) - 1, path[-1], dist
    return best_idx, best_point, best_dist


def lookahead_point(path: List[Point2D], pose: Pose,
                    distance: float) -> Point2D:
    """Point ``distance`` metres ahead of the closest point along the path.

    Falls back to the path end when less than ``distance`` remains.
    """
    if not path:
        return Point2D(pose.x, pose.y)
    idx, closest, _ = closest_point_on_path(path, pose)

    # Not enough path left when the closest point is the final vertex.
    if idx + 1 >= len(path):
        return path[-1]

    remaining = distance
    # 1. Partial walk along the closest segment.
    seg_end = path[idx + 1]
    seg_len = closest.distance_to(seg_end)
    if seg_len >= remaining:
        ratio = remaining / max(seg_len, 1e-9)
        return Point2D(closest.x + ratio * (seg_end.x - closest.x),
                       closest.y + ratio * (seg_end.y - closest.y))
    remaining -= seg_len

    # 2. Continue along subsequent segments.
    i = idx + 1
    while i < len(path) - 1:
        step = path[i].distance_to(path[i + 1])
        if step >= remaining:
            ratio = remaining / max(step, 1e-9)
            return Point2D(path[i].x + ratio * (path[i + 1].x - path[i].x),
                           path[i].y + ratio * (path[i + 1].y - path[i].y))
        remaining -= step
        i += 1
    return path[-1]


def distance_to_point(pose: Pose, point: Point2D) -> float:
    return math.hypot(point.x - pose.x, point.y - pose.y)


def reached_position(pose: Pose, point: Point2D, tolerance: float) -> bool:
    return distance_to_point(pose, point) <= tolerance


def reached_pose(pose: Pose, target: Pose, xy_tolerance: float,
                 yaw_tolerance: float) -> bool:
    return (reached_position(pose, Point2D(target.x, target.y), xy_tolerance)
            and abs(angle_difference(target.theta, pose.theta))
            <= yaw_tolerance)


def path_bounds(path: List[Point2D]) -> Optional[Tuple[float, float,
                                                       float, float]]:
    """(x_min, y_min, x_max, y_max) or None for empty paths."""
    if not path:
        return None
    xs = [p.x for p in path]
    ys = [p.y for p in path]
    return min(xs), min(ys), max(xs), max(ys)


def _projection_parameter(pose: Pose, a: Point2D, b: Point2D) -> float:
    ab_x, ab_y = b.x - a.x, b.y - a.y
    denom = ab_x * ab_x + ab_y * ab_y
    if denom < 1e-12:
        return 0.0
    return ((pose.x - a.x) * ab_x + (pose.y - a.y) * ab_y) / denom
