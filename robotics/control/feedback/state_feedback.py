"""Pole placement via Ackermann's formula and closed-loop simulation."""
from __future__ import annotations

import numpy as np

from robotics.common.math.numerical_methods import rk4_step


def controllability_matrix(A, B):
    """[B, AB, A^2 B, ...] for the pair (A, B)."""
    A = np.asarray(A, dtype=float)
    B = np.asarray(B, dtype=float)
    n = A.shape[0]
    blocks = [B]
    for _ in range(n - 1):
        blocks.append(A @ blocks[-1])
    return np.hstack(blocks)


def is_controllable(A, B, tol=1e-9):
    """Rank test on the controllability matrix."""
    C = controllability_matrix(A, B)
    return bool(np.linalg.matrix_rank(C, tol=tol) == A.shape[0])


def ackermann_poles(A, B, poles):
    """State feedback K placing the eigenvalues of (A - BK) at ``poles``.

    Implements Ackermann's formula ``K = e_n^T C^-1 phi(A)`` (SISO); raises
    ValueError when the pair is not controllable. Returns K with shape
    (1, n) so that ``A - B @ K`` is well-defined.
    """
    A = np.asarray(A, dtype=float)
    B = np.asarray(B, dtype=float)
    n = A.shape[0]
    if B.shape[1] != 1:
        raise ValueError("Ackermann's formula requires a single input")
    if not is_controllable(A, B):
        raise ValueError("(A, B) is not controllable")
    poles = np.asarray(poles, dtype=float).ravel()
    if len(poles) != n:
        raise ValueError("one pole per state is required")
    # desired characteristic polynomial coefficients (monic, descending)
    phi_coeffs = np.poly(poles)
    phi_A = np.zeros((n, n))
    for i, c in enumerate(phi_coeffs):      # phi(A) = A^n + c_{n-1} A^{n-1}...
        phi_A += c * np.linalg.matrix_power(A, n - i)
    C = controllability_matrix(A, B)
    e_n = np.zeros(n)
    e_n[-1] = 1.0
    K_vec = (e_n @ np.linalg.inv(C)) @ phi_A
    return K_vec.reshape(1, n)


def simulate_closed_loop(A, B, K, x0, duration, dt=0.01):
    """RK4 simulation of x_dot = (A - B K) x; returns (times, states)."""
    A = np.asarray(A, dtype=float)
    B = np.asarray(B, dtype=float)
    K = np.asarray(K, dtype=float)
    Acl = A - B @ K

    def f(x):
        return Acl @ x

    n = A.shape[0]
    x = np.asarray(x0, dtype=float).ravel()
    steps = max(1, int(round(duration / dt)))
    times = np.linspace(0.0, duration, steps + 1)
    states = np.zeros((steps + 1, n))
    states[0] = x
    for i in range(steps):
        x = rk4_step(f, x, dt)
        states[i + 1] = x
    return times, states
