"""Full serial-chain dynamics: inverse dynamics, forward dynamics, energy."""
from __future__ import annotations

import numpy as np

from robotics.dynamics.rigid_body.mass_matrix import SerialChain
from robotics.dynamics.rigid_body.coriolis_matrix import coriolis_matrix
from robotics.dynamics.rigid_body.gravity_compensation import gravity_vector


class RobotDynamics(SerialChain):
    """Serial-chain dynamics model: tau = M(q) qdd + C(q, qd) qd + G(q)."""

    def inverse_dynamics(self, q, qd, qdd):
        """Required joint torques for the given motion state."""
        qd = np.asarray(qd, dtype=float).ravel()
        qdd = np.asarray(qdd, dtype=float).ravel()
        return (self.mass_matrix(q) @ qdd
                + coriolis_matrix(self, q, qd) @ qd
                + gravity_vector(self, q))

    def forward_dynamics(self, q, qd, tau):
        """Joint accelerations produced by applied torques tau."""
        tau = np.asarray(tau, dtype=float).ravel()
        qd = np.asarray(qd, dtype=float).ravel()
        rhs = tau - coriolis_matrix(self, q, qd) @ qd - gravity_vector(self, q)
        return np.linalg.solve(self.mass_matrix(q), rhs)

    def total_energy(self, q, qd):
        """Kinetic + potential energy (conserved under zero torque + damping)."""
        return self.kinetic_energy(q, qd) + self.potential_energy(q)

    def regressor_columns(self, q, qd, qdd):
        """Numeric regressor by central differences of the inverse dynamics.

        Column k is d(tau)/d(theta_k) for the standard minimal parameter set
        (inertial parameters stacked); useful for ``identification``.
        """
        from robotics.common.math.numerical_methods import finite_difference_jacobian
        f = lambda x: self.inverse_dynamics(x[:self.n], x[self.n:2 * self.n],
                                            x[2 * self.n:])
        return finite_difference_jacobian(f, np.concatenate([q, qd, qdd]))
