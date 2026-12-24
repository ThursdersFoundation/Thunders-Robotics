"""Position PID with velocity and gravity feed-forward (joint loops)."""
from __future__ import annotations

import numpy as np

from robotics.control.pid.pid import PID


class PositionPID:
    """Joint-space position loop.

    ``u = PID(target - q) + kv * (target_vel - 0) + gravity_ff`` - the PID
    handles position error while optional feed-forward terms carry the
    known velocity and gravity loads.
    """

    def __init__(self, kp, ki, kd, kv=0.0, output_limits=(-np.inf, np.inf),
                 anti_windup="clamping", kaw=0.1):
        self.pid = PID(kp, ki, kd, output_limits, anti_windup, kaw)
        self.kv = float(kv)

    def step(self, target_pos, current_pos, target_vel=0.0,
             current_vel=None, gravity_ff=0.0):
        """Compute the effort command for one axis."""
        del current_vel  # reserved for damping-style extensions
        feedback = self.pid.step(float(target_pos), float(current_pos))
        return feedback + self.kv * (float(target_vel) - 0.0) + \
            float(gravity_ff)

    def reset(self):
        self.pid.reset()
