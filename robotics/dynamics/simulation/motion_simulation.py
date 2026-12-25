"""Kinematic motion simulation of the Thunders omni base."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle


def simulate_omni_motion(twist_fn, duration, dt=0.01, initial_pose=(0.0, 0.0, 0.0),
                         lag_tau=0.0, noise_std=0.0, rng=None):
    """Integrate body-frame twists (vx, vy, omega) into world poses.

    ``twist_fn(t)`` returns the commanded body twist; ``lag_tau`` > 0 adds a
    first-order actuator lag; ``noise_std`` adds zero-mean Gaussian noise to
    the executed twist (useful for odometry-drift studies).

    Returns ``(times, poses Nx3 [x, y, theta], executed_twists Nx3)``.
    """
    rng = rng if rng is not None else np.random.default_rng(0)
    pose = np.asarray(initial_pose, dtype=float).copy()
    n_steps = max(1, int(round(duration / dt)))
    times = np.linspace(0.0, duration, n_steps + 1)
    poses = np.zeros((n_steps + 1, 3))
    twists = np.zeros((n_steps + 1, 3))
    poses[0] = pose
    executed = np.asarray(twist_fn(0.0), dtype=float).copy()
    for i in range(n_steps):
        cmd = np.asarray(twist_fn(times[i]), dtype=float).ravel()
        if lag_tau > 0.0:
            alpha = dt / (lag_tau + dt)
            executed = executed + alpha * (cmd - executed)
        else:
            executed = cmd.copy()
        if noise_std > 0.0:
            executed = executed + rng.normal(0.0, noise_std, 3)
        c, s = np.cos(pose[2]), np.sin(pose[2])
        vx, vy, omega = executed
        pose = pose + dt * np.array([
            c * vx - s * vy,
            s * vx + c * vy,
            omega,
        ])
        pose[2] = wrap_angle(pose[2])
        poses[i + 1] = pose
        twists[i + 1] = executed
    return times, poses, twists


def wheel_speeds_from_twist(base_params, twist):
    """Inverse omni kinematics: wheel speeds reproducing a body twist."""
    vx, vy, omega = np.asarray(twist, dtype=float).ravel()
    angles = base_params.wheel_angles_rad
    return (base_params.wheel_unit_vectors @ np.array([vx, vy])
            + base_params.base_radius * omega) / base_params.wheel_radius


def twist_from_wheel_speeds(base_params, wheel_speeds):
    """Least-squares forward omni kinematics (4 wheels -> 3-DoF twist)."""
    wheel_speeds = np.asarray(wheel_speeds, dtype=float).ravel()
    A = np.column_stack([
        base_params.wheel_unit_vectors,
        np.full(base_params.n_wheels, base_params.base_radius),
    ]) / base_params.wheel_radius
    solution, *_ = np.linalg.lstsq(A, wheel_speeds, rcond=None)
    return solution
