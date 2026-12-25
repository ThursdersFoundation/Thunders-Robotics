"""Gravity torques G(q) = dU/dq of a serial chain (exact, via COM Jacobians)."""
from __future__ import annotations

import numpy as np


def gravity_vector(chain, q):
    """Joint torques needed to hold configuration q against gravity.

    ``G_i = sum_links m * g_up . Jv_com[:, i]`` with g_up = (0, 0, 9.81);
    equivalent to the exact gradient of the potential energy.
    """
    q = np.asarray(q, dtype=float)
    G = np.zeros(chain.n)
    for st in chain.link_states(q):
        G += st.mass * (st.Jv_com.T @ chain.g_up)
    return G


def gravity_compensation_torque(chain, q):
    """Alias of :func:`gravity_vector` (the feed-forward compensation term)."""
    return gravity_vector(chain, q)


def gravity_vector_with_payload(chain, q, payload_mass, payload_com):
    """Gravity torques including a point payload attached at ``payload_com``."""
    G = gravity_vector(chain, q)
    q = np.asarray(q, dtype=float)
    # payload hangs at the end-effector origin; reuse the EE Jacobian columns
    Ts = chain.link_states(q)
    ee_state = Ts[-1]
    J_ee = ee_state.Jv_com.copy()
    # EE Jacobian at the COM == origin Jacobian for the last link shifted by
    # the payload offset; recompute directly from the link states:
    J_payload = _payload_jacobian(chain, q, payload_com)
    return G + payload_mass * (J_payload.T @ chain.g_up)


def _payload_jacobian(chain, q, payload_com):
    """Translational Jacobian of a point rigidly attached to the last link."""
    from robotics.kinematics.forward.forward_kinematics import forward_kinematics
    from robotics.common.math.linear_algebra import skew

    Ts = forward_kinematics(chain.links, q)
    frames = [np.eye(4)] + Ts[:-1]
    T_last = Ts[-1]
    R = T_last[:3, :3]
    r = R @ np.asarray(payload_com, dtype=float)
    p_point = T_last[:3, 3] + r
    J = np.zeros((3, chain.n))
    for j in range(chain.n):
        z_j = frames[j][:3, 2]
        p_j = frames[j][:3, 3]
        J[:, j] = np.cross(z_j, p_point - p_j)
    return J
