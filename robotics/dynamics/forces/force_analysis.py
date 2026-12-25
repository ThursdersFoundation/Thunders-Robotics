"""Static wrench composition, equilibrium checks and wheel load sharing."""
from __future__ import annotations

import numpy as np


def compose_wrenches(entries):
    """Sum wrenches applied at different points into one about the origin.

    ``entries``: iterable of ``(force, torque, application_point)`` triples;
    the returned torque is ``sum M_i + sum p_i x F_i``.
    """
    F_total = np.zeros(3)
    M_total = np.zeros(3)
    for force, torque, point in entries:
        force = np.asarray(force, dtype=float).ravel()
        torque = np.asarray(torque, dtype=float).ravel()
        point = np.asarray(point, dtype=float).ravel()
        F_total += force
        M_total += torque + np.cross(point, force)
    return F_total, M_total


def static_equilibrium_residual(entries):
    """(sum F, sum M) - both should be ~0 for static equilibrium."""
    return compose_wrenches(entries)


def wheel_load_distribution(base_params, com_offset=(0.0, 0.0),
                            total_mass=None):
    """Vertical wheel loads via minimum-norm solution of the balance equations.

    Unknowns w_i >= 0 (4 loads); constraints: sum w = m g, sum w x = 0 about
    the COM offset, sum w y = 0. The minimum-norm solution distributes the
    load symmetrically when the COM is centred.
    """
    m = base_params.mass if total_mass is None else float(total_mass)
    dx, dy = com_offset
    positions = base_params.base_radius * base_params.wheel_unit_vectors
    A = np.zeros((3, base_params.n_wheels))
    A[0, :] = 1.0
    A[1, :] = positions[:, 0] - dx     # moment about y: sum (x_i - dx) w_i
    A[2, :] = positions[:, 1] - dy     # moment about x: sum (y_i - dy) w_i
    b = np.array([m * 9.81, 0.0, 0.0])
    w, *_ = np.linalg.lstsq(A, b, rcond=None)
    return w
