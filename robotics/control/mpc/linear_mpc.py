"""Linear MPC with box-constrained projected solution."""
from __future__ import annotations

import numpy as np

from robotics.control.mpc.mpc_constraints import BoxConstraints


class LinearMPC:
    """Finite-horizon LQP: min sum x'Qx + u'Ru over the prediction.

    The unconstrained solution is the standard batched least-squares
    ``U* = (T'Qt + Rt)^-1 T'Q S x0``; with box constraints a projected
    gradient refinement is applied on top of it.
    """

    def __init__(self, A, B, Q, R, horizon, constraints=None,
                 refine_iters=200):
        A = np.asarray(A, dtype=float)
        B = np.asarray(B, dtype=float)
        Q = np.asarray(Q, dtype=float)
        R = np.asarray(R, dtype=float)
        if horizon < 1:
            raise ValueError("horizon must be >= 1")
        self.nx = A.shape[0]
        self.nu = B.shape[1]
        self.N = int(horizon)
        self.A, self.B, self.Q, self.R = A, B, Q, R
        self.constraints = constraints
        self.refine_iters = int(refine_iters)

        # powers of A
        A_pow = [np.eye(self.nx)]
        for _ in range(self.N):
            A_pow.append(A_pow[-1] @ A)
        self._A_pow = A_pow

        # S (N*nx, nx) and T (N*nx, N*nu)
        S = np.vstack([A_pow[i + 1] for i in range(self.N)])
        T = np.zeros((self.N * self.nx, self.N * self.nu))
        for i in range(self.N):           # prediction step i (0-based)
            for j in range(i + 1):        # input j affects it with A^(i-j) B
                T[i * self.nx:(i + 1) * self.nx,
                  j * self.nu:(j + 1) * self.nu] = A_pow[i - j] @ B
        self.S, self.T = S, T

        Q_bar = np.kron(np.eye(self.N), Q)
        Q_bar[-self.nx:, -self.nx:] += Q       # terminal weight = Q again
        R_bar = np.kron(np.eye(self.N), R)
        H = T.T @ Q_bar @ T + R_bar
        self.Q_bar, self.R_bar, self.H = Q_bar, R_bar, H
        self._chol = np.linalg.cholesky(H)

    def _solve_unconstrained(self, x0):
        x0 = np.asarray(x0, dtype=float).ravel()
        g = self.T.T @ self.Q_bar @ (self.S @ x0)
        # solve H U = -g via the Cholesky factor
        z = np.linalg.solve(self._chol, -g)
        return np.linalg.solve(self._chol.T, z)

    def compute_control(self, x0):
        """Return (first control u0, full U sequence)."""
        U = self._solve_unconstrained(x0)
        if self.constraints is not None and not self.constraints.is_feasible(U):
            # projected gradient refinement from the unconstrained solution
            x0v = np.asarray(x0, dtype=float).ravel()
            step = 1.0 / (2.0 * np.linalg.norm(self.H, ord=2) + 1e-12)
            for _ in range(self.refine_iters):
                grad = self.H @ U + self.T.T @ self.Q_bar @ (self.S @ x0v)
                U = self.constraints.project(U - step * grad)
        u0 = U[:self.nu]
        return u0, U

    def rollout(self, x0, U):
        """Open-loop state prediction under control sequence U."""
        x0 = np.asarray(x0, dtype=float).ravel()
        U = np.asarray(U, dtype=float).ravel()
        states = [x0.copy()]
        x = x0
        for k in range(self.N):
            u = U[k * self.nu:(k + 1) * self.nu]
            x = self.A @ x + self.B @ u
            states.append(x.copy())
        return np.asarray(states)
