"""Hobby/industrial servo model: rate-limited second-order position response."""
from __future__ import annotations

import numpy as np

from robotics.common.math.numerical_methods import rk4_step


class ServoMotorModel:
    """Position servo: command -> angle with bandwidth and rate limit.

    The un-torqued dynamics approximate the closed inner loop of a servo as a
    second-order system ``theta_dd = w_n^2 (cmd - theta) - 2 zeta w_n theta_d``
    plus an output rate limit (gear/electronics slew) and deadband.
    """

    def __init__(self, omega_n=18.0, zeta=1.0, rate_limit=6.0,
                 deadband=0.005, initial_angle=0.0):
        if omega_n <= 0 or zeta <= 0:
            raise ValueError("omega_n and zeta must be positive")
        self.omega_n = float(omega_n)
        self.zeta = float(zeta)
        self.rate_limit = float(rate_limit)
        self.deadband = float(deadband)
        self.angle = float(initial_angle)
        self.rate = 0.0

    def _command(self, cmd):
        cmd = float(cmd)
        err = cmd - self.angle
        if abs(err) < self.deadband:
            return self.angle
        return cmd

    def state_derivative(self, state, cmd):
        theta, rate = state
        target = self._command(cmd)
        ddtheta = (self.omega_n ** 2 * (target - theta)
                   - 2.0 * self.zeta * self.omega_n * rate)
        # rate limit clamps the achieved speed
        rate_dot = ddtheta
        return np.array([rate, rate_dot])

    def step(self, cmd, dt):
        """Advance one dt towards the command; returns the new angle."""
        x = np.array([self.angle, self.rate])
        x = rk4_step(lambda s: self.state_derivative(s, cmd), x, dt)
        self.rate = float(np.clip(x[1], -self.rate_limit, self.rate_limit))
        self.angle = float(x[0])
        return self.angle

    def simulate(self, commands, dt):
        """Track a command sequence; returns the angle array."""
        angles = np.zeros(len(commands))
        for i, cmd in enumerate(commands):
            angles[i] = self.angle
            self.step(cmd, dt)
        return angles

    def reset(self, angle=0.0):
        self.angle = float(angle)
        self.rate = 0.0
