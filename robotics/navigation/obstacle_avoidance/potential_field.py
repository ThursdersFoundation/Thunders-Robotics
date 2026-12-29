"""Artificial potential fields: attractive + repulsive navigation."""
from __future__ import annotations

import numpy as np


class PotentialField:
    """Gradient navigation potential towards a goal with disc obstacles.

    Attractive: ``U_att = 0.5 k_att |p - goal|^2``.
    Repulsive (d < d0): ``U_rep = 0.5 k_rep (1/d - 1/d0)^2``.

    ``tangential_gain`` > 0 adds a perpendicular (vortex) component to the
    repulsive force so the robot slides around obstacles instead of getting
    trapped in the classic on-axis saddle point.
    """

    def __init__(self, goal, k_att=1.0, k_rep=0.5, influence_radius=0.8,
                 obstacle_margin=0.15, tangential_gain=0.7):
        self.goal = np.asarray(goal, dtype=float)
        self.k_att = float(k_att)
        self.k_rep = float(k_rep)
        self.d0 = float(influence_radius)
        self.margin = float(obstacle_margin)
        self.tangential_gain = float(tangential_gain)

    def attractive_force(self, p):
        """-grad U_att."""
        return -self.k_att * (np.asarray(p, dtype=float) - self.goal)

    def repulsive_force(self, p, obstacles):
        """-grad U_rep summed over disc obstacles (cx, cy, radius).

        The repulsion fades linearly to zero while approaching the goal
        (goal-fade), preventing the equilibrium where repulsion balances
        attraction right next to the goal.
        """
        p = np.asarray(p, dtype=float)
        goal_dist = float(np.linalg.norm(p - self.goal))
        # quadratic goal-fade: repulsion (and its vortex) must decay faster
        # than the linear attraction, otherwise the two balance into a
        # permanent limit cycle around the goal
        fade = min(1.0, (goal_dist / self.d0) ** 2)
        if fade <= 0.0:
            return np.zeros(2)
        force = np.zeros(2)
        for cx, cy, radius in obstacles:
            diff = p - np.array([cx, cy])
            d = float(np.linalg.norm(diff)) - radius - self.margin
            if d <= 1e-6:
                # inside the margin: push straight out
                unit = diff / max(np.linalg.norm(diff), 1e-9)
                force += self.k_rep * 100.0 * unit
            elif d < self.d0:
                unit = diff / max(np.linalg.norm(diff), 1e-9)
                mag = self.k_rep * (1.0 / d - 1.0 / self.d0) / d ** 2
                force += mag * unit
                if self.tangential_gain > 0.0:
                    # goal-seeking vortex: pick the perpendicular direction
                    # that aligns with the goal bearing, so the robot slides
                    # around the obstacle towards the goal instead of
                    # circulating forever
                    to_goal = self.goal - p
                    norm = float(np.linalg.norm(to_goal))
                    if norm > 1e-9:
                        to_goal = to_goal / norm
                        perp = np.array([-unit[1], unit[0]])
                        sign = 1.0 if float(perp @ to_goal) >= 0.0 else -1.0
                        force += self.tangential_gain * mag * sign * perp
        return fade * force

    def total_force(self, p, obstacles):
        """Attractive + repulsive force at p."""
        return self.attractive_force(p) + self.repulsive_force(p, obstacles)

    def plan(self, start, obstacles, step=0.05, max_iter=2000, tol=0.05,
             stop_at_local_minimum=True):
        """Gradient descent to the goal; returns (points, reached, reason)."""
        p = np.asarray(start, dtype=float).copy()
        points = [p.copy()]
        for _ in range(max_iter):
            dist_goal = float(np.linalg.norm(p - self.goal))
            if dist_goal < tol:
                return points, True, "reached goal"
            force = self.total_force(p, obstacles)
            norm = np.linalg.norm(force)
            if norm < 1e-9:
                if stop_at_local_minimum:
                    return points, False, "stuck in local minimum"
                break
            # shrink the step while approaching the goal: fixed-length steps
            # would otherwise straddle the acceptance ball forever
            step_len = min(step, max(dist_goal / 2.0, 1e-9))
            p = p + step_len * force / norm
            points.append(p.copy())
        return points, False, "max_iter reached"
