"""Cascade PID: position loop feeding a velocity loop."""
from __future__ import annotations

import numpy as np

from robotics.control.pid.pid import PID


class CascadePID:
    """Outer position PID -> velocity setpoint -> inner velocity PID -> effort.

    The outer output is clamped to ``velocity_limits`` so the inner loop
    always receives a physically sensible rate command.
    """

    def __init__(self, kp_outer, ki_outer, kp_inner, ki_inner,
                 velocity_limits=(-np.inf, np.inf),
                 effort_limits=(-np.inf, np.inf)):
        self.outer = PID(kp_outer, ki_outer, 0.0,
                         output_limits=velocity_limits)
        self.inner = PID(kp_inner, ki_inner, 0.0,
                         output_limits=effort_limits)
        self.velocity_limits = (float(velocity_limits[0]),
                                float(velocity_limits[1]))

    def step(self, target_pos, current_pos, current_vel, dt):
        """One cascade step; returns the effort command."""
        vel_cmd = self.outer.step(float(target_pos), float(current_pos), dt)
        vel_cmd = float(np.clip(vel_cmd, self.velocity_limits[0],
                                self.velocity_limits[1]))
        return self.inner.step(vel_cmd, float(current_vel), dt)

    def reset(self):
        self.outer.reset()
        self.inner.reset()
