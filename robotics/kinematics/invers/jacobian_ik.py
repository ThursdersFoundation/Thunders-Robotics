"""Pseudo-inverse IK with null-space (redundancy) resolution."""
from __future__ import annotations

import numpy as np

from robotics.kinematics.forward.forward_kinematics import forward_kinematics
from robotics.kinematics.inverse.numerical_ik import IKResult, _diagnose
from robotics.kinematics.jacobian.jacobian_inverse import damped_pseudo_inverse
from robotics.kinematics.jacobian.jacobian_matrix import geometric_jacobian
from robotics.kinematics.transformations.homogeneous_transform import pose_error


def solve_ik_pseudo_inverse(links, target_T, q0, damping=0.02, tol=1e-10,
                            max_iter=300, max_step=0.3):
    """Iterate ``dq = J^+ e`` with damping and a per-iteration step limit."""
    q = np.array(q0, dtype=float)
    target = np.asarray(target_T, dtype=float)
    history = []
    for it in range(1, max_iter + 1):
        T = forward_kinematics(links, q)[-1]
        e = pose_error(T, target)
        history.append(float(np.linalg.norm(e)))
        if np.linalg.norm(e) < tol:
            return _diagnose(links, q, target, it, history)
        J = geometric_jacobian(links, q)
        dq = damped_pseudo_inverse(J, damping) @ e
        norm = np.linalg.norm(dq)
        if norm > max_step:
            dq *= max_step / norm
        q = q + dq
    return _diagnose(links, q, target, max_iter, history, "max_iter reached")


def solve_ik_nullspace(links, target_T, q0, q_rest, k_null=0.05,
                       damping=0.02, tol=1e-10, max_iter=300):
    """IK that also pulls towards a rest posture via the Jacobian nullspace.

    ``dq = J^+ e + (I - J^+ J) k_null (q_rest - q)`` - the null-space term
    does not affect the end-effector task (to first order) but steers the
    redundancy towards joint limits / preferred posture.
    """
    q = np.array(q0, dtype=float)
    q_rest = np.asarray(q_rest, dtype=float).ravel()
    target = np.asarray(target_T, dtype=float)
    history = []
    for it in range(1, max_iter + 1):
        T = forward_kinematics(links, q)[-1]
        e = pose_error(T, target)
        err = float(np.linalg.norm(e))
        history.append(err)
        if err < tol:
            return _diagnose(links, q, target, it, history)
        J = geometric_jacobian(links, q)
        # Anneal both the damping and the posture pull with the task error:
        # far away they stabilise the iteration, near the goal they fade so
        # the damped projector no longer disturbs the (exact) task step.
        fade = min(1.0, err / 0.05)
        J_pinv = damped_pseudo_inverse(J, max(1e-8, damping * fade))
        dq_task = J_pinv @ e
        dq_null = (np.eye(q.size) - J_pinv @ J) @ (
            k_null * fade * (q_rest - q))
        dq = dq_task + dq_null
        norm = np.linalg.norm(dq)
        if norm > 0.4:
            dq *= 0.4 / norm
        q = q + dq
    return _diagnose(links, q, target, max_iter, history, "max_iter reached")
