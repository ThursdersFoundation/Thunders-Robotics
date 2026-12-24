"""Multi-axis trajectory generation from waypoints."""
from __future__ import annotations

import numpy as np

from robotics.control.trajectory.polynomial_trajectory import (
    PolynomialTrajectory,
    quintic_coefficients,
)
from robotics.control.trajectory.velocity_profile import TrapezoidalProfile


class TrajectoryGenerator:
    """Builds smooth time-parameterised trajectories through waypoints.

    Segment durations come from a trapezoidal profile of the euclidean
    distance; each axis then gets a quintic polynomial with matching
    endpoint velocities/accelerations (zero at the ends).
    """

    def __init__(self, waypoints, v_max=1.0, a_max=1.0):
        waypoints = np.asarray(waypoints, dtype=float)
        if waypoints.ndim != 2 or waypoints.shape[0] < 2:
            raise ValueError("need at least 2 waypoints of shape (n, dims)")
        self.waypoints = waypoints
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        self.dims = waypoints.shape[1]
        self._segments = []
        self._start_times = []
        t0 = 0.0
        for i in range(len(waypoints) - 1):
            p0, p1 = waypoints[i], waypoints[i + 1]
            dist = float(np.linalg.norm(p1 - p0))
            profile = TrapezoidalProfile(dist, self.v_max, self.a_max)
            T = max(profile.total_time, 1e-3)
            axes = []
            for d in range(self.dims):
                coeffs = quintic_coefficients(p0[d], 0.0, 0.0,
                                              p1[d], 0.0, 0.0, T)
                axes.append(PolynomialTrajectory(coeffs, T))
            self._segments.append(axes)
            self._start_times.append(t0)
            t0 += T
        self.total_duration = t0

    def sample(self, t):
        """(positions, velocities, accelerations) at global time t."""
        t = float(np.clip(t, 0.0, self.total_duration))
        seg_idx = len(self._segments) - 1
        for i in range(len(self._segments)):
            if t < self._start_times[i] + self._segments[i][0].duration:
                seg_idx = i
                break
        local_t = t - self._start_times[seg_idx]
        seg = self._segments[seg_idx]
        pos = np.zeros(self.dims)
        vel = np.zeros(self.dims)
        acc = np.zeros(self.dims)
        for d, axis in enumerate(seg):
            pos[d], vel[d], acc[d] = axis.sample(local_t)
        return pos, vel, acc


class MultiAxisTrajectory:
    """Wrapper exposing the sampled trajectory as an iterable of dicts."""

    def __init__(self, trajectory, dt=0.02):
        self.trajectory = trajectory
        self.dt = float(dt)
        self.times = np.arange(0.0, trajectory.total_duration + 1e-12, dt)

    def frames(self):
        """List of {t, pos, vel, acc} frames covering the trajectory."""
        frames = []
        for t in self.times:
            pos, vel, acc = self.trajectory.sample(t)
            frames.append({"t": float(t), "pos": pos, "vel": vel,
                           "acc": acc})
        return frames
