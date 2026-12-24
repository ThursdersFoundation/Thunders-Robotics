"""Nonlinear MPC via single-shooting gradient descent."""
from __future__ import annotations

import numpy as np

from robotics.control.mpc.mpc_constraints import BoxConstraints
from robotics.common.math.numerical_methods import finite_difference_jacobian


class NonlinearMPC:
    """Shooting NMPC: optimise the control sequence U for the nonlinear
    discrete plant ``f(x, u)`` by finite-difference gradient descent with
    optional box projection."""

    def __init__(self, f_discrete, nx, nu, Q, R, horizon, constraints=None,
                 learning_rate=0.02, iters=150, fd_eps=1e-5):
        if horizon < 1:
            raise ValueError("horizon must be >= 1")
        self.f = f_discrete
        self.nx, self.nu = int(nx), int(nu)
        self.N = int(horizon)
        self.Q = np.asarray(Q, dtype=float)
        self.R = np.asarray(R, dtype=float)
        self.constraints = constraints
        self.learning_rate = float(learning_rate)
        self.iters = int(iters)
        self.fd_eps = float(fd_eps)
        if self.constraints is None:
            self.constraints = BoxConstraints(-1e6, 1e6, self.N * self.nu)

    def rollout_cost(self, x0, U):
        """Stage + terminal cost of the shooting rollout."""
        x0 = np.asarray(x0, dtype=float).ravel()
        U = np.asarray(U, dtype=float).ravel()
        x = x0.copy()
        cost = 0.0
        for k in range(self.N):
            u = U[k * self.nu:(k + 1) * self.nu]
            cost += float(x @ self.Q @ x) + float(u @ self.R @ u)
            x = np.asarray(self.f(x, u), dtype=float).ravel()
        cost += float(x @ self.Q @ x)
        return cost, x

    def compute_control(self, x0, u_init=None):
        """Return (first control, cost) after gradient refinement."""
        x0 = np.asarray(x0, dtype=float).ravel()
        m = self.N * self.nu
        U = (np.zeros(m) if u_init is None
             else np.asarray(u_init, dtype=float).ravel().copy())
        U = self.constraints.project(U)

        def cost_fn(u):
            return self.rollout_cost(x0, u)[0]

        for _ in range(self.iters):
            grad = finite_difference_jacobian(cost_fn, U,
                                              eps=self.fd_eps).ravel()
            U = self.constraints.project(U - self.learning_rate * grad)
        cost, _ = self.rollout_cost(x0, U)
        return U[:self.nu], float(cost)
