"""Generic PID controller with anti-windup and derivative filtering."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class PIDGains:
    """PID gains."""

    kp: float
    ki: float
    kd: float


class PID:
    """Discrete PID: u = Kp e + Ki integral(e) - Kd d(measurement)/dt.

    Anti-windup options: ``"clamping"`` (skip integration while saturated in
    the error direction) or ``"back_calculation"`` (feed the saturation error
    back into the integrator with gain ``kaw``). The derivative acts on the
    measurement (never on the setpoint) and can be low-pass filtered with
    time constant ``derivative_tau``.
    """

    def __init__(self, kp, ki, kd, output_limits=(-np.inf, np.inf),
                 anti_windup="clamping", kaw=0.1, derivative_tau=0.0):
        if anti_windup not in ("clamping", "back_calculation"):
            raise ValueError("anti_windup must be 'clamping' or "
                             "'back_calculation'")
        if derivative_tau < 0:
            raise ValueError("derivative_tau must be >= 0")
        self.gains = PIDGains(float(kp), float(ki), float(kd))
        self.output_limits = (float(output_limits[0]),
                              float(output_limits[1]))
        self.anti_windup = anti_windup
        self.kaw = float(kaw)
        self.derivative_tau = float(derivative_tau)
        self.reset()

    def reset(self):
        """Zero the integrator and derivative state."""
        self.integral = 0.0
        self._prev_measurement = None
        self._d_filtered = 0.0

    def _clamp(self, u):
        return float(np.clip(u, self.output_limits[0], self.output_limits[1]))

    def step(self, setpoint, measurement, dt):
        """One control step; returns the saturated output."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        error = float(setpoint) - float(measurement)

        # derivative on measurement, optionally low-pass filtered
        derivative = 0.0
        if self._prev_measurement is not None:
            raw_d = (float(measurement) - self._prev_measurement) / dt
            if self.derivative_tau > 0.0:
                alpha = dt / (self.derivative_tau + dt)
                self._d_filtered += alpha * (raw_d - self._d_filtered)
            else:
                self._d_filtered = raw_d
            derivative = self._d_filtered
        self._prev_measurement = float(measurement)

        p = self.gains.kp * error
        d = -self.gains.kd * derivative

        unsaturated = p + self.integral + d
        u = self._clamp(unsaturated)

        # integrator update with the selected anti-windup strategy
        if self.anti_windup == "clamping":
            drives_deeper = (error > 0 and unsaturated >=
                             self.output_limits[1]) or \
                (error < 0 and unsaturated <= self.output_limits[0])
            if not drives_deeper:
                self.integral += self.gains.ki * error * dt
        else:
            sat_error = u - unsaturated
            self.integral += self.gains.ki * error * dt + \
                self.kaw * sat_error * dt
        return self._clamp(p + self.integral + d)
