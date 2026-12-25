"""Forward kinematics of serial chains described with standard DH parameters."""
from __future__ import annotations

import numpy as np


def dh_transform(a, alpha, d, theta):
    """Standard DH link transform: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


def forward_kinematics(links, q):
    """Cumulative transforms T_0..i of a serial chain.

    ``links`` is a sequence of DH rows ``(a, alpha, d, theta_offset)``
    (``ArmLink`` objects work too - they expose ``.dh``); ``q`` holds the
    joint variables, so each joint uses ``theta = q_i + theta_offset_i``.

    Returns the list ``[T_01, T_02, ..., T_0n]`` of 4x4 matrices.
    """
    if len(links) != len(q):
        raise ValueError(f"chain has {len(links)} links but {len(q)} joint values")
    T = np.eye(4)
    transforms = []
    for link, qi in zip(links, q):
        dh = getattr(link, "dh", None)
        if dh is None:
            dh = tuple(link)
        a, alpha, d, offset = dh
        T = T @ dh_transform(a, alpha, d, qi + offset)
        transforms.append(T.copy())
    return transforms


def end_effector_pose(links, q):
    """Final 4x4 pose T_0n of the chain."""
    return forward_kinematics(links, q)[-1]


def link_origins(links, q):
    """Positions of every frame origin plus the base, shape (n + 1, 3)."""
    origins = [np.zeros(3)]
    for T in forward_kinematics(links, q):
        origins.append(T[:3, 3].copy())
    return np.asarray(origins)
