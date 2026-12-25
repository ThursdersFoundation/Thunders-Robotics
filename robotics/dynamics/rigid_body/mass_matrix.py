"""Serial-chain mass matrix M(q) built from per-link COM Jacobians.

For a chain of revolute links the kinetic energy is
``T = 0.5 qd^T M(q) qd`` with

    M(q) = sum_i [ m_i Jv_i^T Jv_i + Jw_i^T R_i I_i R_i^T Jw_i ]

where ``Jv_i`` / ``Jw_i`` are the COM translational and angular Jacobians of
link i and ``I_i`` its inertia about the COM expressed in the link frame.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from robotics.common.math.linear_algebra import skew
from robotics.kinematics.forward.forward_kinematics import forward_kinematics


@dataclass
class LinkState:
    """Per-link kinematic quantities needed by the dynamic terms."""

    R: np.ndarray            # world orientation of the link frame
    p_com: np.ndarray        # world position of the link COM
    Jv_com: np.ndarray       # 3 x n translational Jacobian of the COM
    Jw: np.ndarray           # 3 x n angular Jacobian (unit z axes)
    mass: float
    inertia_world: np.ndarray  # 3x3 inertia about COM in world orientation


@dataclass
class SerialChain:
    """Dynamics-ready wrapper around a list of ``ArmLink`` parameters."""

    links: list
    gravity: tuple = (0.0, 0.0, -9.81)
    n: int = field(init=False)

    def __post_init__(self):
        self.n = len(self.links)
        self.gravity = np.asarray(self.gravity, dtype=float)

    @property
    def g_up(self):
        """Gravity direction with positive sign (used for potentials)."""
        return -self.gravity

    def link_states(self, q):
        """All ``LinkState`` objects for configuration ``q``."""
        Ts = forward_kinematics(self.links, q)
        frames = [np.eye(4)] + Ts[:-1]      # T_00 ... T_0,n-1
        states = []
        for i, link in enumerate(self.links):
            T = Ts[i]
            R = T[:3, :3]
            r = R @ np.asarray(link.com, dtype=float)
            p_com = T[:3, 3] + r
            z = frames[i][:3, 2]
            p_prev = frames[i][:3, 3]
            # angular Jacobian: joint axes up to and including joint i
            Jw = np.zeros((3, self.n))
            Jv_o = np.zeros((3, self.n))
            for j in range(i + 1):
                z_j = frames[j][:3, 2]
                p_j = frames[j][:3, 3]
                Jw[:, j] = z_j
                Jv_o[:, j] = np.cross(z_j, T[:3, 3] - p_j)
            Jv_com = Jv_o - skew(r) @ Jw
            inertia_world = R @ np.diag(np.asarray(link.inertia, dtype=float)) @ R.T
            states.append(LinkState(R=R, p_com=p_com, Jv_com=Jv_com,
                                    Jw=Jw, mass=link.mass,
                                    inertia_world=inertia_world))
        return states

    def mass_matrix(self, q):
        """n x n symmetric positive-definite joint-space mass matrix."""
        M = np.zeros((self.n, self.n))
        for st in self.link_states(q):
            M += st.mass * (st.Jv_com.T @ st.Jv_com)
            M += st.Jw.T @ st.inertia_world @ st.Jw
        return 0.5 * (M + M.T)          # enforce exact symmetry

    def kinetic_energy(self, q, qd):
        """0.5 qd^T M(q) qd."""
        qd = np.asarray(qd, dtype=float).ravel()
        return 0.5 * float(qd @ self.mass_matrix(q) @ qd)

    def potential_energy(self, q):
        """Sum of m * g * h over the link COMs."""
        U = 0.0
        for st in self.link_states(q):
            U += st.mass * float(self.g_up @ st.p_com)
        return U
