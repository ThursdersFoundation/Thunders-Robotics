"""Torque requirements: gravity + payload, wheel drive torques, friction."""
from __future__ import annotations

import numpy as np

from robotics.dynamics.rigid_body.gravity_compensation import gravity_vector
from robotics.dynamics.rigid_body.coriolis_matrix import coriolis_matrix


def static_gravity_torques(chain, q, payload_mass=0.0, payload_com=None):
    """Gravity torques incl. an optional point payload on the last link."""
    tau = gravity_vector(chain, q)
    if payload_mass > 0.0:
        com = np.zeros(3) if payload_com is None \
            else np.asarray(payload_com, dtype=float)
        from robotics.dynamics.rigid_body.gravity_compensation import \
            gravity_vector_with_payload
        tau = gravity_vector_with_payload(chain, q, payload_mass, com)
    return tau


def dynamic_torque_required(chain, q, qd, qdd):
    """Total torque M qdd + C qd + G for a feed-forward trajectory."""
    qd = np.asarray(qd, dtype=float).ravel()
    qdd = np.asarray(qdd, dtype=float).ravel()
    return chain.mass_matrix(q) @ qdd + coriolis_matrix(chain, q, qd) @ qd \
        + gravity_vector(chain, q)


def wheel_drive_torque(base_params, linear_accel, speed, crr=0.02,
                       incline_deg=0.0):
    """Tractive torque per wheel for the omni base.

    ``F_total = m a + m g (crr cos(phi) + sin(phi))`` split over the wheels;
    torque = F / n * wheel_radius.
    """
    phi = np.deg2rad(float(incline_deg))
    m = base_params.mass
    F_total = m * float(linear_accel) + m * 9.81 * (
        crr * np.cos(phi) + np.sin(phi))
    per_wheel_force = F_total / base_params.n_wheels
    return per_wheel_force * base_params.wheel_radius


def friction_torque(qd, friction_model):
    """Joint friction torque at velocity qd (see forces.friction_model)."""
    return friction_model.torque(qd)
