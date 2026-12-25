"""Stepper motor model: stepping geometry, torque vs speed, rate limits."""
from __future__ import annotations

import numpy as np


class StepperMotor:
    """Hybrid stepper: step geometry, microstepping and speed-torque limits.

    ``pull_out_curve`` approximates the speed-torque envelope with a
    piecewise-linear (speed, torque) break-point table.
    """

    def __init__(self, step_angle_deg=1.8, holding_torque=0.45,
                 max_step_rate=2000.0, pull_out_points=None):
        if step_angle_deg <= 0:
            raise ValueError("step angle must be positive")
        self.step_angle_rad = np.deg2rad(step_angle_deg)
        self.holding_torque = float(holding_torque)
        self.max_step_rate = float(max_step_rate)
        self.pull_out_points = (pull_out_points
                                if pull_out_points is not None
                                else [(0.0, holding_torque),
                                      (500.0, holding_torque * 0.6),
                                      (1500.0, holding_torque * 0.3),
                                      (max_step_rate, 0.0)])
        self._position_steps = 0

    def angle_per_step(self, microstepping=1):
        """Electrical step angle (rad) at the given microstepping factor."""
        if microstepping < 1 or microstepping != int(microstepping):
            raise ValueError("microstepping must be a positive integer")
        return self.step_angle_rad / microstepping

    def angle_after(self, steps, microstepping=1):
        """Absolute shaft angle (rad) after ``steps`` full-step increments."""
        return float(steps) * self.angle_per_step(microstepping)

    def steps_for_angle(self, angle, microstepping=1):
        """Integer step count (rounded) to reach ``angle`` rad."""
        return int(round(angle / self.angle_per_step(microstepping)))

    def pull_out_torque(self, speed_steps_per_s):
        """Available torque at a stepping speed (interpolated envelope)."""
        points = self.pull_out_points
        speeds = np.array([p[0] for p in points])
        torques = np.array([p[1] for p in points])
        return float(np.interp(speed_steps_per_s, speeds, torques))

    def can_execute(self, speed_steps_per_s, load_torque):
        """True when the load is inside the pull-out envelope at that speed."""
        return load_torque <= self.pull_out_torque(speed_steps_per_s)

    def command_sequence(self, target_angle, microstepping=1):
        """Sequence of incremental step counts to reach a target angle."""
        total = self.steps_for_angle(target_angle, microstepping)
        return [1] * total if total >= 0 else [-1] * (-total)

    def simulate_steps(self, step_commands, dt, load_torque=0.0):
        """Angle trajectory following +-1 step commands with rate limiting."""
        angle = 0.0
        steps_done = 0
        min_dt_per_step = 1.0 / self.max_step_rate
        angles = []
        pending_cool = 0.0
        for cmd in step_commands:
            if abs(cmd) != 1:
                raise ValueError("commands must be +1 or -1 steps")
            if pending_cool > 0.0:
                pending_cool -= dt
            if pending_cool <= 0.0 and self.can_execute(
                    1.0 / max(dt, min_dt_per_step), load_torque):
                angle += cmd * self.angle_per_step(1)
                steps_done += cmd
                pending_cool = min_dt_per_step
            angles.append(angle)
        return np.asarray(angles)
