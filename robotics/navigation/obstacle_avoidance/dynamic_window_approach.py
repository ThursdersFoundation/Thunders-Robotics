"""Dynamic Window Approach (DWA) local planner for differential drive."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle


class DynamicWindowApproach:
    """Sample (v, omega) in the reachable window, rollout, score, select."""

    def __init__(self, max_speed=0.8, max_yaw_rate=1.5, max_accel=1.2,
                 max_dyaw_rate=3.0, dt=0.1, predict_time=2.0,
                 robot_radius=0.2, heading_weight=1.2, clearance_weight=0.6,
                 velocity_weight=0.3):
        self.max_speed = float(max_speed)
        self.max_yaw_rate = float(max_yaw_rate)
        self.max_accel = float(max_accel)
        self.max_dyaw_rate = float(max_dyaw_rate)
        self.dt = float(dt)
        self.predict_time = float(predict_time)
        self.robot_radius = float(robot_radius)
        self.heading_weight = float(heading_weight)
        self.clearance_weight = float(clearance_weight)
        self.velocity_weight = float(velocity_weight)

    def dynamic_window(self, v_current, w_current):
        """(vmin, vmax, wmin, wmax) reachable within one control period."""
        vmin = max(0.0, v_current - self.max_accel * self.dt)
        vmax = min(self.max_speed, v_current + self.max_accel * self.dt)
        wmin = max(-self.max_yaw_rate, w_current - self.max_dyaw_rate * self.dt)
        wmax = min(self.max_yaw_rate, w_current + self.max_dyaw_rate * self.dt)
        return vmin, vmax, wmin, wmax

    def rollout(self, pose, v, w):
        """Constant-(v, w) open-loop trajectory: list of (x, y, theta)."""
        x, y, theta = np.asarray(pose, dtype=float)
        traj = [(float(x), float(y), float(theta))]
        steps = max(1, int(round(self.predict_time / self.dt)))
        for _ in range(steps):
            x += v * np.cos(theta) * self.dt
            y += v * np.sin(theta) * self.dt
            theta = wrap_angle(theta + w * self.dt)
            traj.append((float(x), float(y), float(theta)))
        return traj

    def _clearance(self, traj, obstacles):
        """Minimum obstacle distance along the trajectory (capped at 2 m)."""
        best = 2.0
        for x, y, _ in traj:
            for cx, cy, radius in obstacles:
                d = float(np.hypot(x - cx, y - cy)) - radius
                if d < self.robot_radius:
                    return 0.0
                best = min(best, d)
        return best

    def _heading_score(self, traj, goal):
        """1 - normalised angle between final heading and the goal bearing."""
        x, y, theta = traj[-1]
        goal_angle = np.arctan2(goal[1] - y, goal[0] - x)
        err = abs(wrap_angle(goal_angle - theta))
        return 1.0 - err / np.pi

    def plan(self, pose, v_current, w_current, goal, obstacles,
             n_v=9, n_w=17):
        """Return (best_v, best_w, best_traj, best_score)."""
        vmin, vmax, wmin, wmax = self.dynamic_window(v_current, w_current)
        best = None
        for v in np.linspace(vmin, vmax, max(2, n_v)):
            for w in np.linspace(wmin, wmax, max(2, n_w)):
                traj = self.rollout(pose, v, w)
                clearance = self._clearance(traj, obstacles)
                if clearance <= 0.0:
                    continue
                score = (self.heading_weight * self._heading_score(traj, goal)
                         + self.clearance_weight * min(clearance, 1.0)
                         + self.velocity_weight * v / self.max_speed)
                if best is None or score > best[3]:
                    best = (float(v), float(w), traj, float(score))
        if best is None:
            return 0.0, 0.0, [tuple(np.asarray(pose, dtype=float))], 0.0
        return best
