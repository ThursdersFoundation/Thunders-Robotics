"""DC motor model: electrical + mechanical dynamics, torque-speed curve."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from robotics.common.math.numerical_methods import rk4_step


@dataclass
class DCMotorParams:
    """Electro-mechanical parameters of a brushed DC motor."""

    resistance: float = 0.5      # ohm
    inductance: float = 1e-3     # H
    torque_constant: float = 0.05    # N m / A (kt == ke in SI)
    back_emf_constant: float = 0.05  # V s / rad
    rotor_inertia: float = 2e-4  # kg m^2
    viscous_friction: float = 1e-4   # N m s / rad


class DCMotor:
    """State (current, speed); voltage input; RK4 integration."""

    def __init__(self, params=None):
        self.params = params if params is not None else DCMotorParams()
        p = self.params
        if p.torque_constant <= 0 or p.resistance <= 0:
            raise ValueError("torque constant and resistance must be positive")

    @property
    def p(self):
        return self.params

    def state_derivative(self, state, voltage, load_torque=0.0):
        """d(current, speed)/dt for the two first-order equations."""
        current, speed = float(state[0]), float(state[1])
        di = (voltage - p_res(self) * current
              - self.p.back_emf_constant * speed) / self.p.inductance
        domega = (self.p.torque_constant * current - load_torque
                  - self.p.viscous_friction * speed) / self.p.rotor_inertia
        return np.array([di, domega])

    def step(self, state, voltage, dt, load_torque=0.0):
        """One RK4 step; returns the new (current, speed)."""
        return rk4_step(lambda s: self.state_derivative(s, voltage, load_torque),
                        np.asarray(state, dtype=float), dt)

    def simulate(self, voltage, duration, dt=1e-3, load_torque=0.0,
                 initial_state=(0.0, 0.0)):
        """Constant-voltage response; returns (times, currents, speeds)."""
        x = np.asarray(initial_state, dtype=float)
        n = max(1, int(round(duration / dt)))
        times = np.linspace(0.0, duration, n + 1)
        states = np.zeros((n + 1, 2))
        states[0] = x
        for i in range(n):
            x = self.step(x, voltage, dt, load_torque)
            states[i + 1] = x
        return times, states[:, 0], states[:, 1]

    def steady_state_speed(self, voltage, load_torque=0.0):
        """omega_ss = (kt V / R - T_load) / (b + kt ke / R)."""
        p = self.p
        numerator = p.torque_constant * voltage / p.resistance - load_torque
        denominator = p.viscous_friction + (
            p.torque_constant * p.back_emf_constant / p.resistance)
        return numerator / denominator

    def stall_torque(self, voltage):
        """Locked-rotor torque kt V / R."""
        return self.p.torque_constant * voltage / self.p.resistance

    def no_load_speed(self, voltage):
        """Free-running speed V / ke."""
        return voltage / self.p.back_emf_constant

    def torque_speed_curve(self, voltage, speeds):
        """Motor torque at each speed for the given voltage."""
        speeds = np.asarray(speeds, dtype=float)
        return (self.p.torque_constant / self.p.resistance) * (
            voltage - self.p.back_emf_constant * speeds)


def p_res(motor):
    """Small helper to silence linters when accessing resistance."""
    return motor.params.resistance
