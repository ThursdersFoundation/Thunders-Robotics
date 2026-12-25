"""Single rigid-body dynamics: inertia tensors, momentum, Euler equations."""
from __future__ import annotations

import numpy as np


def inertia_tensor_box(mass, dims):
    """Inertia tensor (about the COM, principal axes) of a solid box.

    ``dims`` = (dx, dy, dz) edge lengths.
    """
    dx, dy, dz = np.asarray(dims, dtype=float)
    m = float(mass)
    return np.diag([
        m / 12.0 * (dy ** 2 + dz ** 2),
        m / 12.0 * (dx ** 2 + dz ** 2),
        m / 12.0 * (dx ** 2 + dy ** 2),
    ])


def inertia_tensor_cylinder(mass, radius, height):
    """Inertia tensor of a solid cylinder about its centre (z = axis)."""
    m, r, h = float(mass), float(radius), float(height)
    return np.diag([
        m / 12.0 * (3.0 * r ** 2 + h ** 2),
        m / 12.0 * (3.0 * r ** 2 + h ** 2),
        0.5 * m * r ** 2,
    ])


def parallel_axis(I_com, mass, offset):
    """Steiner: inertia about a point displaced by ``offset`` from the COM."""
    I_com = np.asarray(I_com, dtype=float)
    d = np.asarray(offset, dtype=float).ravel()
    return I_com + mass * (np.eye(3) * (d @ d) - np.outer(d, d))


def angular_momentum(R_world_link, I_link, omega_world):
    """World-frame angular momentum L = R I R^T omega."""
    R = np.asarray(R_world_link, dtype=float)
    I_world = R @ np.asarray(I_link, dtype=float) @ R.T
    return I_world @ np.asarray(omega_world, dtype=float).ravel()


def euler_equations(I_diag, omega, tau):
    """Solve the Euler equations I omega_dot = tau - omega x (I omega).

    ``I_diag`` are the principal moments; returns omega_dot.
    """
    I = np.asarray(I_diag, dtype=float).ravel()
    omega = np.asarray(omega, dtype=float).ravel()
    tau = np.asarray(tau, dtype=float).ravel()
    return (tau - np.cross(omega, I * omega)) / I


def rotational_kinetic_energy(omega, I):
    """0.5 omega^T I omega (world-frame I and omega, or both body-frame)."""
    omega = np.asarray(omega, dtype=float).ravel()
    return 0.5 * float(omega @ np.asarray(I, dtype=float) @ omega)
