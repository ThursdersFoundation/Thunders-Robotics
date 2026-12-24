"""Velocity PID: PI-dominant loop for wheel/joint speed control."""
from __future__ import annotations

import numpy as np

from robotics.control.pid.pid import PID


class VelocityPID:
    """Velocity loop - derivative is disabled by default (noisy on rates)."""

    def __init__(self, kp, ki, kd=0.0, output_limits=(-np.inf, np.inf),
                 anti_windup="back_calculation", kaw=0.1):
        self.pid = PID(kp, ki, kd, output_limits, anti_windup, kaw)

    def step(self, target_vel, current_vel, dt):
        """Compute the effort command for one velocity axis."""
        return self.pid.step(float(target_vel), float(current_vel), dt)

    def reset(self):
        self.pid.reset()
