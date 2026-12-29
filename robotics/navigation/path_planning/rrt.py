"""Rapidly-exploring Random Tree (RRT) in a 2-D circle-obstacle world."""
from __future__ import annotations

import numpy as np


def segment_circle_distance(p0, p1, center, radius):
    """Minimum distance between a segment and a disc; (dist, inside_flag)."""
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    center = np.asarray(center, dtype=float)
    d = p1 - p0
    denom = d @ d
    if denom < 1e-12:
        dist, _ = _point_disc(p0, center, radius)
        return dist, False
    t = float(np.clip(((center - p0) @ d) / denom, 0.0, 1.0))
    closest = p0 + t * d
    dist = float(np.linalg.norm(closest - center))
    return dist, dist < radius


def _point_disc(p, center, radius):
    return float(np.linalg.norm(p - center)), bool(
        np.linalg.norm(p - center) < radius)


def point_collides(point, obstacles, margin=0.0):
    """True when the point is inside any obstacle disc (plus margin)."""
    point = np.asarray(point, dtype=float)
    for cx, cy, r in obstacles:
        if np.linalg.norm(point - np.array([cx, cy])) < r + margin:
            return True
    return False


def segment_collides(p0, p1, obstacles, margin=0.0):
    """True when the segment intersects any obstacle disc (plus margin)."""
    for cx, cy, r in obstacles:
        dist, hit = segment_circle_distance(p0, p1, (cx, cy), r + margin)
        if hit:
            return True
    return False


class _Node:
    __slots__ = ("pos", "parent")

    def __init__(self, pos, parent=None):
        self.pos = np.asarray(pos, dtype=float)
        self.parent = parent


def rrt_plan(start, goal, obstacles, bounds, step=0.3, max_iter=5000,
             goal_bias=0.05, tolerance=0.25, margin=0.05, rng=None,
             seed=None):
    """RRT for a point robot among circular obstacles.

    ``bounds`` = (xmin, ymin, xmax, ymax); returns a list of (x, y) waypoints
    (start ... goal) or None when no connection is found within max_iter.
    """
    rng = rng if rng is not None else np.random.default_rng(seed)
    if point_collides(start, obstacles, margin) or \
            point_collides(goal, obstacles, margin):
        raise ValueError("start or goal is inside an obstacle")
    nodes = [_Node(start)]
    for _ in range(max_iter):
        if rng.random() < goal_bias:
            target = np.asarray(goal, dtype=float)
        else:
            target = np.array([rng.uniform(bounds[0], bounds[2]),
                               rng.uniform(bounds[1], bounds[3])])
        nearest = min(nodes, key=lambda n: float(np.linalg.norm(n.pos - target)))
        direction = target - nearest.pos
        norm = np.linalg.norm(direction)
        if norm < 1e-9:
            continue
        new_pos = nearest.pos + direction / norm * min(step, norm)
        if segment_collides(nearest.pos, new_pos, obstacles, margin):
            continue
        node = _Node(new_pos, nearest)
        nodes.append(node)
        if np.linalg.norm(new_pos - np.asarray(goal)) <= tolerance:
            goal_node = _Node(goal, node)
            if not segment_collides(node.pos, np.asarray(goal), obstacles, margin):
                return _trace(goal_node)
    return None


def _trace(node):
    points = []
    while node is not None:
        points.append((float(node.pos[0]), float(node.pos[1])))
        node = node.parent
    return points[::-1]
