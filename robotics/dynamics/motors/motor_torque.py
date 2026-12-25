"""Gearbox effects, RMS torque sizing and thermal duty checks."""
from __future__ import annotations

import numpy as np


def gearbox_output(torque_in, speed_in, ratio, efficiency=0.9):
    """Output (torque, speed) through a reduction gearbox.

    ``ratio`` > 1 reduces speed; torque scales by ratio * efficiency.
    """
    if ratio <= 0:
        raise ValueError("gear ratio must be positive")
    return ratio * efficiency * float(torque_in), float(speed_in) / ratio


def reflected_inertia(load_inertia, ratio):
    """Load inertia seen at the motor shaft: J_load / ratio^2."""
    if ratio <= 0:
        raise ValueError("gear ratio must be positive")
    return float(load_inertia) / ratio ** 2


def rms_torque(torques, dt):
    """RMS torque over a motion cycle (thermal sizing quantity)."""
    torques = np.abs(np.asarray(torques, dtype=float).ravel())
    if len(torques) == 0:
        return 0.0
    return float(np.sqrt(np.mean(torques ** 2)))


def thermal_check(torques, dt, continuous_rating, peak_torque=None,
                  peak_rating=None):
    """Return (ok, rms, margin) for a duty cycle against motor ratings."""
    rms = rms_torque(torques, dt)
    ok = rms <= continuous_rating
    if peak_torque is not None and peak_rating is not None:
        ok = ok and abs(float(peak_torque)) <= peak_rating
    margin = continuous_rating - rms
    return bool(ok), rms, margin


def required_motor_torque(load_inertia, angular_accel, load_torque,
                          ratio=1.0, efficiency=0.9):
    """Motor-side torque for a load: reflected inertia + transmitted torque.

    ``tau_motor = J_load / ratio^2 * alpha_motor + T_load / (ratio * eff)``.
    """
    if ratio <= 0 or efficiency <= 0:
        raise ValueError("ratio and efficiency must be positive")
    alpha_motor = float(angular_accel) * ratio
    inertia_term = reflected_inertia(load_inertia, ratio) * alpha_motor
    load_term = float(load_torque) / (ratio * efficiency)
    return inertia_term + load_term
