"""Numerical methods: finite differences, root finding, least squares, RK4.

These helpers back the iterative kinematics/dynamics algorithms (IK,
Coriolis matrices, forward simulations) without requiring scipy.
"""
from __future__ import annotations

import numpy as np


def finite_difference_jacobian(f, x, eps=1e-6):
    """Jacobian of vector-valued ``f`` at ``x`` by central differences.

    ``f`` maps an n-vector to an m-vector; the step is scaled by |x_i|.
    """
    x = np.asarray(x, dtype=float)
    f0 = np.asarray(f(x), dtype=float)
    n, m = x.size, f0.size
    J = np.zeros((m, n))
    for i in range(n):
        h = eps * max(1.0, abs(x[i]))
        dx = np.zeros(n)
        dx[i] = h
        J[:, i] = (np.asarray(f(x + dx), dtype=float)
                   - np.asarray(f(x - dx), dtype=float)) / (2.0 * h)
    return J


def newton_root(f, x0, jac=None, tol=1e-10, max_iter=50):
    """Newton iteration for f(x) = 0. Returns (x, converged)."""
    x = np.array(x0, dtype=float)
    for _ in range(max_iter):
        r = np.asarray(f(x), dtype=float)
        if np.linalg.norm(r) < tol:
            return x, True
        J = np.asarray(jac(x), dtype=float) if jac is not None \
            else finite_difference_jacobian(f, x)
        try:
            step = np.linalg.solve(J, -r)
        except np.linalg.LinAlgError:
            return x, False
        x = x + step
    return x, bool(np.linalg.norm(np.asarray(f(x), dtype=float)) < tol)


def gauss_newton(residual, x0, jac=None, tol=1e-10, max_iter=100, damping=0.0):
    """Gauss-Newton minimisation of ``0.5 * ||residual(x)||^2``.

    ``damping > 0`` turns it into Levenberg-Marquardt style damped steps.
    Returns (x, converged).
    """
    x = np.array(x0, dtype=float)
    for _ in range(max_iter):
        r = np.asarray(residual(x), dtype=float)
        if np.linalg.norm(r) < tol:
            return x, True
        J = np.asarray(jac(x), dtype=float) if jac is not None \
            else finite_difference_jacobian(residual, x)
        H = J.T @ J + damping * np.eye(x.size)
        try:
            step = np.linalg.solve(H, -J.T @ r)
        except np.linalg.LinAlgError:
            return x, False
        x = x + step
    return x, bool(np.linalg.norm(np.asarray(residual(x), dtype=float)) < tol)


def backtracking_line_search(f, x, gradient, direction, alpha0=1.0,
                             rho=0.5, c=1e-4, max_trials=32):
    """Armijo backtracking search; returns the accepted step length."""
    alpha = alpha0
    f0 = float(np.asarray(f(x), dtype=float).ravel()[0])
    g_dot_d = float(gradient @ direction)
    for _ in range(max_trials):
        if f(x + alpha * direction) <= f0 + c * alpha * g_dot_d:
            return alpha
        alpha *= rho
    return alpha


def rk4_step(f, x, dt, *args):
    """One classical Runge-Kutta 4 step for x' = f(x, *args)."""
    x = np.asarray(x, dtype=float)
    k1 = np.asarray(f(x, *args), dtype=float)
    k2 = np.asarray(f(x + 0.5 * dt * k1, *args), dtype=float)
    k3 = np.asarray(f(x + 0.5 * dt * k2, *args), dtype=float)
    k4 = np.asarray(f(x + dt * k3, *args), dtype=float)
    return x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def integrate_rk4(f, x0, t_span, n_steps, *args):
    """Integrate x' = f(x, *args) over t_span with n_steps RK4 steps.

    Returns ``(times, states)`` with states shaped (n_steps + 1, n).
    """
    x = np.array(x0, dtype=float)
    dt = (t_span[1] - t_span[0]) / n_steps
    times = np.linspace(t_span[0], t_span[1], n_steps + 1)
    states = np.zeros((n_steps + 1, x.size))
    states[0] = x
    for i in range(n_steps):
        x = rk4_step(f, x, dt, *args)
        states[i + 1] = x
    return times, states


def least_squares(A, b, ridge=0.0):
    """Solve min ||A x - b||^2 via the normal equations (optional ridge)."""
    A = np.asarray(A, dtype=float)
    b = np.asarray(b, dtype=float).ravel()
    H = A.T @ A + ridge * np.eye(A.shape[1])
    return np.linalg.solve(H, A.T @ b)
