"""Position-only forward kinematics helpers."""
from __future__ import annotations

import numpy as np

from robotics.kinematics.forward.forward_kinematics import forward_kinematics


def end_effector_position(links, q):
    """3-vector position of the end effector (origin of the final frame)."""
    T = forward_kinematics(links, q)[-1]
    return T[:3, 3].copy()


def positions_chain(links, q):
    """Positions of all frame origins (base first), shape (n + 1, 3)."""
    return np.array([T[:3, 3] for T in forward_kinematics(links, q)])


def workspace_reach(links, n_samples=2000, rng=None):
    """Monte-Carlo estimate of the reachable radius of the end effector."""
    rng = rng if rng is not None else np.random.default_rng(0)
    lower = np.full(len(links), -np.pi)
    upper = np.full(len(links), np.pi)
    positions = []
    for _ in range(n_samples):
        q = rng.uniform(lower, upper)
        positions.append(end_effector_position(links, q))
    positions = np.asarray(positions)
    return float(np.max(np.linalg.norm(positions, axis=1)))
