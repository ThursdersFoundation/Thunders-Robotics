"""Linear Quadratic Regulator via Riccati iteration."""
from __future__ import annotations

import numpy as np


def solve_dare(A, B, Q, R, max_iter=5000, tol=1e-10):
    """Discrete-time algebraic Riccati equation by fixed-point iteration.

    ``P = A' P A - A' P B (R + B' P B)^-1 B' P A + Q``; returns P.
    """
    A = np.asarray(A, dtype=float)
    B = np.asarray(B, dtype=float)
    Q = np.asarray(Q, dtype=float)
    R = np.asarray(R, dtype=float)
    P = Q.copy()
    for _ in range(max_iter):
        BtP = B.T @ P
        S = R + BtP @ B
        P_new = A.T @ P @ A - A.T @ P @ B @ np.linalg.solve(S, BtP @ A) + Q
        P_new = 0.5 * (P_new + P_new.T)
        if np.max(np.abs(P_new - P)) < tol:
            return P_new
        P = P_new
    return P


def lqr_gain(A, B, Q, R):
    """Optimal feedback gain K = (R + B'PB)^-1 B'PA for the DARE solution."""
    A = np.asarray(A, dtype=float)
    B = np.asarray(B, dtype=float)
    P = solve_dare(A, B, Q, R)
    BtP = B.T @ P
    S = R + BtP @ B
    return np.linalg.solve(S, BtP @ A)
