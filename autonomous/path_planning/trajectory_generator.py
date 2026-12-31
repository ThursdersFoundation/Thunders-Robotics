"""Trajectory generation - forward-simulating velocity commands.

Provides:
* unicycle rollouts of (v, w) pairs - the primitive used by DWA/VO;
* arc-based candidate generation for sampling-based local planners;
* time parameterization of geometric paths with a trapezoidal
  forward-backward velocity pass.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Point2D, Pose, Twist


@dataclass
class TrajectoryPoint:
    """One timed waypoint of a parameterized trajectory."""
    time: float
    pose: Pose
    speed: float


def rollout_unicycle(pose: Pose, v: float, w: float, dt: float,
                     steps: int) -> List[Pose]:
    """Exact unicycle integration (midpoint heading) of (v, w) for `steps`."""
    poses = [Pose(pose.x, pose.y, pose.theta)]
    x, y, th = pose.x, pose.y, pose.theta
    for _ in range(steps):
        if abs(w) < 1e-9:
            x += v * dt * math.cos(th)
            y += v * dt * math.sin(th)
        else:
            x += (v / w) * (math.sin(th + w * dt) - math.sin(th))
            y -= (v / w) * (math.cos(th + w * dt) - math.cos(th))
            th = (th + w * dt + math.pi) % (2 * math.pi) - math.pi
        poses.append(Pose(x, y, th))
    return poses


def generate_velocity_samples(current: Twist, v_range, w_range,
                              n_v: int, n_w: int) -> List[Twist]:
    """Evenly spaced (v, w) grid - the candidate set for local planners."""
    vs = np.linspace(max(v_range[0], 0.0), v_range[1], n_v)
    ws = np.linspace(w_range[0], w_range[1], n_w)
    return [Twist(float(v), float(w)) for v in vs for w in ws]


def generate_arc_trajectories(pose: Pose, current: Twist, dt: float,
                              steps: int, v_samples: int, w_samples: int,
                              v_max: float, w_max: float) -> List[List[Pose]]:
    """Roll out a grid of constant-curvature arcs from ``pose``."""
    arcs = []
    for twist in generate_velocity_samples(
            current, (0.0, v_max), (-w_max, w_max), v_samples, w_samples):
        arcs.append(rollout_unicycle(pose, twist.linear, twist.angular,
                                     dt, steps))
    return arcs


# ---------------------------------------------------------------------- #
def time_parameterize(path: List[Point2D], v_max: float, a_max: float,
                      dt: float, v_start: float = 0.0,
                      v_end: float = 0.0) -> List[TrajectoryPoint]:
    """Assign trapezoidal speeds along a geometric path.

    Classic forward/backward pass: point speeds are limited by
    acceleration going forward, then re-limited so the trajectory can
    decelerate to ``v_end`` at the final point.  Returns timed points
    sampled every ``dt`` seconds.
    """
    if len(path) < 2 or dt <= 0.0:
        return []
    n = len(path)
    segments = [path[i].distance_to(path[i + 1]) for i in range(n - 1)]

    # Speed at every path point.
    v = [0.0] * n
    v[0] = min(v_start, v_max)
    for i in range(n - 1):                       # forward: accelerate
        v[i + 1] = min(v_max, math.sqrt(v[i] ** 2 + 2.0 * a_max * segments[i]))
    v[n - 1] = min(v[n - 1], v_end)              # boundary condition
    for i in range(n - 2, -1, -1):               # backward: decelerate
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2.0 * a_max * segments[i]))

    # Arrival time of each path point (mean speed over the segment).
    t_arrival = [0.0] * n
    for i in range(n - 1):
        mean_speed = max(0.5 * (v[i] + v[i + 1]), 1e-6)
        t_arrival[i + 1] = t_arrival[i] + segments[i] / mean_speed

    # Sample the timed path every dt by walking the segments.
    trajectory: List[TrajectoryPoint] = []
    total_time = t_arrival[-1]
    t = 0.0
    i = 0
    while t <= total_time and i < n - 1:
        while i < n - 2 and t_arrival[i + 1] < t:
            i += 1
        seg_time = max(t_arrival[i + 1] - t_arrival[i], 1e-9)
        alpha = min(max((t - t_arrival[i]) / seg_time, 0.0), 1.0)
        x = path[i].x + alpha * (path[i + 1].x - path[i].x)
        y = path[i].y + alpha * (path[i + 1].y - path[i].y)
        speed = v[i] + alpha * (v[i + 1] - v[i])
        trajectory.append(TrajectoryPoint(
            t, Pose(x, y, _segment_heading(path[i], path[i + 1])), speed))
        t += dt
    trajectory.append(TrajectoryPoint(
        total_time,
        Pose(path[-1].x, path[-1].y, _segment_heading(path[-2], path[-1])),
        v_end))
    return trajectory


def _segment_heading(a: Point2D, b: Point2D) -> float:
    return math.atan2(b.y - a.y, b.x - a.x)
