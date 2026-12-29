"""Pure-pursuit waypoint/path follower for differential drive."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle, distance


class PurePursuit:
    """Follows a polyline path with a constant lookahead distance.

    ``step(pose, v)`` returns the (v, omega) command steering towards the
    lookahead point; the internal progress index advances as the robot gets
    close to successive path points.
    """

    def __init__(self, path, lookahead=0.4, goal_tolerance=0.15,
                 nominal_speed=0.5, max_omega=2.0):
        path = np.asarray(path, dtype=float).reshape(-1, 2)
        if len(path) < 2:
            raise ValueError("path needs at least 2 points")
        self.path = path
        self.lookahead = float(lookahead)
        self.goal_tolerance = float(goal_tolerance)
        self.nominal_speed = float(nominal_speed)
        self.max_omega = float(max_omega)
        self._index = 0

    @property
    def done(self):
        return self._index >= len(self.path) - 1

    def _advance_index(self, position):
        while self._index < len(self.path) - 1 and distance(
                position, self.path[self._index + 1]) < self.lookahead:
            self._index += 1

    def _target_point(self, position):
        """First path point ahead of the progress index that is at least
        ``lookahead`` away - never a point behind the robot's anchor."""
        for i in range(self._index + 1, len(self.path)):
            if distance(position, self.path[i]) >= self.lookahead:
                return self.path[i]
        return self.path[-1]

    def step(self, pose, v=None):
        """Compute (v, omega) for the pose (x, y, theta). Returns None when done."""
        position = np.asarray(pose[:2], dtype=float)
        theta = float(pose[2])
        self._advance_index(position)
        if self.done and distance(position, self.path[-1]) <= self.goal_tolerance:
            return None
        target = self._target_point(position)
        alpha = wrap_angle(np.arctan2(target[1] - position[1],
                                      target[0] - position[0]) - theta)
        speed = self.nominal_speed if v is None else float(v)
        goal_dist = distance(position, self.path[-1])
        speed = min(speed, max(0.1 * speed, speed * goal_dist / 0.6))
        if abs(alpha) > 1.3:
            # target outside the stable pursuit cone (~75 deg): sin(alpha) is
            # ambiguous for pure pursuit - stop and rotate in place instead
            # (driving while turning creates tiny limit cycles)
            omega = np.sign(alpha) * self.max_omega
            speed = 0.0
        else:
            omega = 2.0 * speed * np.sin(alpha) / self.lookahead
        return (float(speed), float(np.clip(omega, -self.max_omega,
                                            self.max_omega)))
