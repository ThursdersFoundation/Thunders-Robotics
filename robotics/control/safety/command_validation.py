"""Twist / joint command validation for the safety gate."""
from __future__ import annotations

import numpy as np

from robotics.common.utilities.units import G_ACCEL


def validate_twist(v, omega, v_max, omega_max, prev_v=None, dt=None,
                   a_max=None, deadman=True):
    """Validate a (v, omega) command; returns (ok, v_safe, omega_safe, reasons).

    Checks: finite values, speed limits, and (when prev_v/dt/a_max given)
    the acceleration jump against the previous command.
    """
    reasons = []
    v_f, w_f = float(v), float(omega)
    if not np.isfinite(v_f) or not np.isfinite(w_f):
        reasons.append("non-finite command")
        return False, 0.0, 0.0, reasons
    v_safe = float(np.clip(v_f, -v_max, v_max))
    w_safe = float(np.clip(w_f, -omega_max, omega_max))
    if abs(v_f) > v_max:
        reasons.append("linear speed clamped")
    if abs(w_f) > omega_max:
        reasons.append("angular speed clamped")
    if prev_v is not None and dt and a_max:
        dv = abs(v_safe - float(prev_v)) / float(dt)
        if dv > a_max:
            reasons.append("acceleration jump limited")
            v_safe = float(prev_v) + np.sign(v_safe - float(prev_v)) \
                * a_max * float(dt)
    if deadman and (abs(v_safe) < 1e-6 and abs(w_safe) < 1e-6):
        reasons.append("deadman zero command")
    ok = not any(r.startswith("non-finite") for r in reasons)
    return ok, v_safe, w_safe, reasons


def sanitize_joint_command(q_target, q_current, lower, upper, max_step):
    """Clamp a joint target into limits and rate-limit the step."""
    q_target = np.asarray(q_target, dtype=float)
    q_current = np.asarray(q_current, dtype=float)
    lower = np.asarray(lower, dtype=float)
    upper = np.asarray(upper, dtype=float)
    clamped = np.clip(q_target, lower, upper)
    delta = clamped - q_current
    norm = float(np.linalg.norm(delta))
    if norm > max_step and norm > 0:
        clamped = q_current + delta * (max_step / norm)
    return clamped
