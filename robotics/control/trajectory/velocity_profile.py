"""Trapezoidal velocity profile with triangular fallback."""
from __future__ import annotations

import numpy as np


class TrapezoidalProfile:
    """Time-optimal trapezoid (or triangle) for a displacement with limits."""

    def __init__(self, distance, v_max, a_max):
        if v_max <= 0 or a_max <= 0:
            raise ValueError("v_max and a_max must be positive")
        self.distance = float(distance)
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        sign = 1.0 if self.distance >= 0 else -1.0
        D = abs(self.distance)
        d_ramp = v_max ** 2 / (2.0 * a_max)
        if D < 1e-12:
            self.shape = "zero"
            self.v_peak, self.t_a, self.t_d, self.t_flat = 0.0, 0.0, 0.0, 0.0
        elif D < 2.0 * d_ramp:
            # triangular: cannot reach v_max
            self.shape = "triangular"
            self.v_peak = float(np.sqrt(D * a_max))
            self.t_a = self.t_d = self.v_peak / a_max
            self.t_flat = 0.0
        else:
            self.shape = "trapezoidal"
            self.v_peak = self.v_max
            self.t_a = self.t_d = v_max / a_max
            self.t_flat = (D - 2.0 * d_ramp) / v_max
        self.sign = sign
        self.total_time = 2.0 * self.t_a + self.t_flat

    def sample(self, t):
        """(position, velocity, acceleration) at time t."""
        t = float(np.clip(t, 0.0, self.total_time))
        s = self.sign
        if self.shape == "zero":
            return 0.0, 0.0, 0.0
        if t < self.t_a:                      # accelerate
            return (s * 0.5 * self.a_max * t ** 2,
                    s * self.a_max * t,
                    s * self.a_max)
        d_acc = 0.5 * self.a_max * self.t_a ** 2
        if t < self.t_a + self.t_flat:        # cruise
            tau = t - self.t_a
            return (s * (d_acc + self.v_peak * tau), s * self.v_peak, 0.0)
        tau = t - self.t_a - self.t_flat      # decelerate
        d_cruise = d_acc + self.v_peak * self.t_flat
        pos = d_cruise + self.v_peak * tau - 0.5 * self.a_max * tau ** 2
        return (s * pos, s * (self.v_peak - self.a_max * tau), -s * self.a_max)
