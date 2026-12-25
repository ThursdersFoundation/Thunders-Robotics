"""Numerical inverse kinematics: Gauss-Newton and damped least squares."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from robotics.common.math.numerical_methods import finite_difference_jacobian
from robotics.kinematics.forward.forward_kinematics import forward_kinematics
from robotics.kinematics.jacobian.jacobian_matrix import geometric_jacobian
from robotics.kinematics.transformations.homogeneous_transform import pose_error


@dataclass
class IKResult:
    """Outcome of an IK solve: solution plus convergence diagnostics."""

    q: np.ndarray
    converged: bool
    iterations: int
    error_norm: float
    position_error: float
    orientation_error: float
    message: str = ""
    history: list = field(default_factory=list)


def _diagnose(links, q, target, iterations, history, message=""):
    T = forward_kinematics(links, q)[-1]
    e = pose_error(T, target)
    return IKResult(
        q=q, converged=bool(np.linalg.norm(e) < 1e-6),
        iterations=iterations, error_norm=float(np.linalg.norm(e)),
        position_error=float(np.linalg.norm(e[:3])),
        orientation_error=float(np.linalg.norm(e[3:])),
        message=message, history=history,
    )


def solve_ik_gauss_newton(links, target_T, q0, tol=1e-10, max_iter=200,
                          damping=1e-6):
    """Gauss-Newton IK on the 6-vector pose error (finite-difference Jacobian)."""
    q = np.array(q0, dtype=float)
    target = np.asarray(target_T, dtype=float)
    history = []

    def residual(x):
        return pose_error(forward_kinematics(links, x)[-1], target)

    for it in range(1, max_iter + 1):
        e = residual(q)
        history.append(float(np.linalg.norm(e)))
        if np.linalg.norm(e) < tol:
            return _diagnose(links, q, target, it, history)
        J = finite_difference_jacobian(residual, q)
        H = J.T @ J + damping * np.eye(q.size)
        try:
            dq = np.linalg.solve(H, -J.T @ e)
        except np.linalg.LinAlgError:
            return _diagnose(links, q, target, it, history,
                             "singular normal matrix")
        q = q + dq
    return _diagnose(links, q, target, max_iter, history, "max_iter reached")


def solve_ik_dls(links, target_T, q0, lam=0.05, tol=1e-10, max_iter=300):
    """Damped least squares IK with the analytic geometric Jacobian.

    ``dq = (J^T J + lam^2 I)^-1 J^T e`` per iteration; robust near
    singularities where plain Gauss-Newton overshoots.
    """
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
        H = J.T @ J + lam ** 2 * np.eye(q.size)
        dq = np.linalg.solve(H, J.T @ e)
        q = q + dq
    return _diagnose(links, q, target, max_iter, history, "max_iter reached")
