"""Collision prediction - will our path hit a moving obstacle?

Two primitives:
* :func:`time_to_collision` - closed-form TTC between two constant-
  velocity discs.
* :class:`CollisionPrediction` - projects tracked obstacles along a
  timed path and reports risks inside a horizon, so avoidance can
  engage *before* the emergency stop has to.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

from ..localization.pose_estimator import Point2D, Pose, Twist
from .obstacle_tracker import TrackedObstacle


def time_to_collision(robot_x: float, robot_y: float,
                      robot_vx: float, robot_vy: float,
                      obs_x: float, obs_y: float,
                      obs_vx: float, obs_vy: float,
                      combined_radius: float,
                      max_time: float = 3.0) -> Optional[float]:
    """Smallest positive time at which the two discs touch, else None.

    Solves |d + u t|^2 = R^2 for t (d = relative position,
    u = relative velocity).
    """
    dx, dy = obs_x - robot_x, obs_y - robot_y
    ux, uy = obs_vx - robot_vx, obs_vy - robot_vy
    rr = combined_radius * combined_radius
    dist_sq = dx * dx + dy * dy
    if dist_sq <= rr:
        return 0.0  # already overlapping

    a = ux * ux + uy * uy
    if a < 1e-9:
        return None  # no relative motion
    b = 2.0 * (dx * ux + dy * uy)
    c = dist_sq - rr
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None  # trajectories never intersect
    sqrt_disc = math.sqrt(disc)
    t1 = (-b - sqrt_disc) / (2.0 * a)
    t2 = (-b + sqrt_disc) / (2.0 * a)
    for t in (t1, t2):
        if 0.0 < t <= max_time:
            return t
    return None


@dataclass
class CollisionRisk:
    """A predicted future collision with one tracked obstacle."""
    track_id: int
    time: float                    # seconds from now
    position: Point2D              # where on our path
    distance_along_path: float     # arc length to that point (m)
    clearance: float               # distance between surfaces at that time


class CollisionPrediction:
    """Projects obstacle tracks over a timed robot path."""

    def __init__(self, robot_radius: float = 0.20, horizon: float = 3.0):
        self.robot_radius = robot_radius
        self.horizon = horizon

    # ------------------------------------------------------------------ #
    def predict(self, poses: Sequence[Pose], speeds: Sequence[float],
                tracks: Sequence[TrackedObstacle],
                dt: float = 0.1) -> List[CollisionRisk]:
        """Walk the path; report the first risk per track inside the horizon.

        ``poses``/``speeds`` describe the robot's planned trajectory
        (e.g. from ``time_parameterize``); ``speeds[i]`` is the speed at
        ``poses[i]``.
        """
        if not poses or not tracks:
            return []
        risks: List[CollisionRisk] = []
        seen_tracks = set()

        # Arc lengths along the path.
        s = [0.0]
        for i in range(1, len(poses)):
            s.append(s[-1] + math.hypot(poses[i].x - poses[i - 1].x,
                                        poses[i].y - poses[i - 1].y))

        t = 0.0
        for i, pose in enumerate(poses):
            speed = speeds[i] if i < len(speeds) else 0.0
            if i > 0:
                t += max(s[i] - s[i - 1], 1e-6) / max(speed, 1e-6)
            if t > self.horizon:
                break
            for track in tracks:
                if track.track_id in seen_tracks:
                    continue
                obs = track.position_at(t)
                clearance = (math.hypot(obs.x - pose.x, obs.y - pose.y)
                             - self.robot_radius - track.radius)
                if clearance <= 0.0:
                    risks.append(CollisionRisk(
                        track_id=track.track_id, time=t,
                        position=Point2D(pose.x, pose.y),
                        distance_along_path=s[i], clearance=clearance))
                    seen_tracks.add(track.track_id)
        return risks

    def predict_with_command(self, pose: Pose, twist: Twist,
                             tracks: Sequence[TrackedObstacle],
                             dt: float = 0.1) -> List[CollisionRisk]:
        """Risks for the constant-command rollout from ``pose``."""
        steps = int(self.horizon / max(dt, 1e-3))
        poses = [pose]
        speeds = []
        x, y, th = pose.x, pose.y, pose.theta
        for _ in range(steps):
            if abs(twist.angular) < 1e-9:
                x += twist.linear * dt * math.cos(th)
                y += twist.linear * dt * math.sin(th)
            else:
                x += (twist.linear / twist.angular) * (
                    math.sin(th + twist.angular * dt) - math.sin(th))
                y -= (twist.linear / twist.angular) * (
                    math.cos(th + twist.angular * dt) - math.cos(th))
                th = (th + twist.angular * dt + math.pi) % (2 * math.pi) - math.pi
            poses.append(Pose(x, y, th))
            speeds.append(twist.linear)
        return self.predict(poses, speeds, tracks, dt)

    # ------------------------------------------------------------------ #
    def time_to_first_collision(self, pose: Pose, twist: Twist,
                                tracks: Sequence[TrackedObstacle],
                                max_time: float = 3.0) -> Optional[float]:
        """Earliest TTC over all tracks for the given robot velocity."""
        vx = twist.linear * math.cos(pose.theta)
        vy = twist.linear * math.sin(pose.theta)
        best: Optional[float] = None
        for track in tracks:
            t = time_to_collision(pose.x, pose.y, vx, vy,
                                  track.position.x, track.position.y,
                                  track.velocity.x, track.velocity.y,
                                  self.robot_radius + track.radius,
                                  max_time)
            if t is not None and (best is None or t < best):
                best = t
        return best
