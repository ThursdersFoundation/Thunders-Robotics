"""Closed-form inverse kinematics for the Thunders 6-DoF spherical-wrist arm.

Structure exploited (see ``robot_parameters.thunders_arm_6dof``):

* joint 1: base yaw about z0 (alpha1 = +90 deg);
* joints 2-3: planar 2R arm in the radial-vertical plane, links a2, a3;
* joints 4-6: spherical wrist, axes intersecting at one point
  (d4 = d5 = 0), wrist rotation ``R36 = Rz(t4) Ry(-t5) Rz(t6)``.

The position of joints 1-3 is decoupled from the orientation (wrist-centre
method), then the wrist angles come from a ZYZ Euler decomposition.
"""
from __future__ import annotations

import numpy as np

from robotics.kinematics.forward.forward_kinematics import forward_kinematics
from robotics.kinematics.inverse.numerical_ik import IKResult
from robotics.kinematics.transformations.euler_angles import zyz_from_matrix


def solve_ik_analytical(links, target_T, elbow="up"):
    """Closed-form IK for the Thunders arm. ``elbow``: "up" or "down" branch.

    Returns an ``IKResult``; ``converted`` False means the target wrist
    centre is unreachable (outside the 2R annulus).
    """
    if len(links) != 6:
        raise ValueError("analytical IK requires the 6-DoF Thunders arm")
    d1 = links[0].d
    a2, a3 = links[1].a, links[2].a
    off2 = links[1].theta_offset
    d6 = links[5].d
    target = np.asarray(target_T, dtype=float)
    R06 = target[:3, :3]
    p_ee = target[:3, 3]

    # wrist centre
    W = p_ee - d6 * R06[:, 2]
    theta1 = float(np.arctan2(W[1], W[0]))
    r = float(np.hypot(W[0], W[1]))
    s = float(W[2] - d1)

    # planar 2R (law of cosines)
    D = (r ** 2 + s ** 2 - a2 ** 2 - a3 ** 2) / (2.0 * a2 * a3)
    if not -1.0 <= D <= 1.0:
        return IKResult(q=np.zeros(6), converged=False, iterations=0,
                        error_norm=float("inf"), position_error=float("inf"),
                        orientation_error=float("inf"),
                        message="wrist centre outside the reachable annulus")
    sign = 1.0 if elbow == "up" else -1.0
    theta3 = sign * float(np.arccos(np.clip(D, -1.0, 1.0)))
    theta2 = float(np.arctan2(s, r)
                   - np.arctan2(a3 * np.sin(theta3), a2 + a3 * np.cos(theta3)))

    q = np.array([theta1, theta2 - off2, theta3, 0.0, 0.0, 0.0])

    # wrist angles: R36 = R03^T R06 = Rz(t4) Ry(-t5) Rz(t6)
    R03 = forward_kinematics(links[:3], q[:3])[-1][:3, :3]
    R36 = R03.T @ R06
    a_e, b_e, c_e = zyz_from_matrix(R36)
    q[3], q[4], q[5] = a_e, -b_e, c_e

    T_check = forward_kinematics(links, q)[-1]
    e = target[:3, 3] - T_check[:3, 3]
    e_norm = float(np.linalg.norm(e))
    return IKResult(
        q=q, converged=bool(e_norm < 1e-8 and
                            np.allclose(T_check[:3, :3], R06, atol=1e-8)),
        iterations=1, error_norm=e_norm,
        position_error=e_norm,
        orientation_error=float(np.linalg.norm(
            _rotvec(T_check[:3, :3].T @ R06))),
        message="analytical solution",
    )


def _rotvec(R):
    """Small helper: axis-angle log vector of R (local import-free form)."""
    cos_theta = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    theta = float(np.arccos(cos_theta))
    if theta < 1e-12:
        return np.zeros(3)
    v = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0],
                        R[1, 0] - R[0, 1]])
    return v / (2.0 * np.sin(theta)) * theta
