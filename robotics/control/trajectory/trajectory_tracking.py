"""Trajectory tracking: PD feedback + velocity/acceleration feed-forward."""
from __future__ import annotations

import numpy as np


class TrajectoryTrackingController:
    """Per-axis tracking law ``u = kp e + kd edot + vel_ff + mass * acc_ff``."""

    def __init__(self, kp, kd, mass=1.0, ff_gain=1.0, u_limits=(-np.inf,
                                                                 np.inf)):
        self.kp = float(kp)
        self.kd = float(kd)
        self.mass = float(mass)
        self.ff_gain = float(ff_gain)
        self.u_limits = (float(u_limits[0]), float(u_limits[1]))

    def step(self, current_pos, current_vel, ref_pos, ref_vel,
             ref_acc=None, dims=None):
        """One tracking step; returns the command vector (or scalar)."""
        current_pos = np.asarray(current_pos, dtype=float)
        current_vel = np.asarray(current_vel, dtype=float)
        ref_pos = np.asarray(ref_pos, dtype=float)
        ref_vel = np.asarray(ref_vel, dtype=float)
        e = ref_pos - current_pos
        edot = ref_vel - current_vel
        u = self.kp * e + self.kd * edot
        if ref_acc is not None:
            u = u + self.ff_gain * self.mass * np.asarray(ref_acc, float)
        u = np.clip(u, self.u_limits[0], self.u_limits[1])
        if dims is None and u.size == 1:
            return float(u.ravel()[0])
        return u
