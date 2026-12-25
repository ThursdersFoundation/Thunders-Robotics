"""Simple physics bodies: particles and planar rigid bodies with RK4."""
from __future__ import annotations

import numpy as np

from robotics.common.math.numerical_methods import rk4_step


def drag_force(velocity, coefficient):
    """Quadratic drag ``-c |v| v`` (2D or 3D)."""
    v = np.asarray(velocity, dtype=float)
    return -coefficient * np.linalg.norm(v) * v


class Particle2D:
    """Point mass in the plane with a force callback ``f(t, state)``."""

    def __init__(self, mass=1.0, position=(0.0, 0.0), velocity=(0.0, 0.0)):
        if mass <= 0:
            raise ValueError("mass must be positive")
        self.mass = float(mass)
        self.state = np.array([*position, *velocity], dtype=float)

    def state_derivative(self, t, state, force_fn):
        F = np.asarray(force_fn(t, state), dtype=float).ravel()
        return np.concatenate([state[2:4], F / self.mass])

    def step(self, t, dt, force_fn):
        self.state = rk4_step(
            lambda s: self.state_derivative(t, s, force_fn), self.state, dt)
        return self.state.copy()

    @property
    def position(self):
        return self.state[:2].copy()

    @property
    def velocity(self):
        return self.state[2:4].copy()


class RigidBody2D:
    """Planar rigid body: state = (x, y, theta, vx, vy, omega).

    Forces are applied with :meth:`apply_force` at a body-frame point,
    producing world forces + torque accumulated for the next step.
    """

    def __init__(self, mass=5.0, inertia=0.1, position=(0.0, 0.0),
                 theta=0.0, velocity=(0.0, 0.0), omega=0.0):
        if mass <= 0 or inertia <= 0:
            raise ValueError("mass and inertia must be positive")
        self.mass = float(mass)
        self.inertia = float(inertia)
        self.state = np.array([*position, theta, *velocity, omega],
                              dtype=float)
        self._force = np.zeros(2)
        self._torque = 0.0

    def apply_force(self, force_world, point_body):
        """Accumulate a world force applied at a body-frame point."""
        force = np.asarray(force_world, dtype=float).ravel()
        point = np.asarray(point_body, dtype=float).ravel()
        c, s = np.cos(self.state[2]), np.sin(self.state[2])
        R = np.array([[c, -s], [s, c]])
        point_world = R @ point
        self._force += force
        # 2-D cross product (np.cross is deprecated for 2-D in NumPy 2.0)
        self._torque += float(point_world[0] * force[1]
                              - point_world[1] * force[0])

    def _derivative(self, state):
        return np.concatenate([
            state[3:6],
            self._force / self.mass,
            [self._torque / self.inertia],
        ])

    def step(self, dt):
        """Advance one RK4 step using the accumulated force/torque."""
        self.state = rk4_step(lambda s: self._derivative(s), self.state, dt)
        self._force = np.zeros(2)
        self._torque = 0.0
        return self.state.copy()
