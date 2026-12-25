"""Time-domain simulator for serial-chain dynamics (tau = M qdd + C qd + G)."""
from __future__ import annotations

import numpy as np

from robotics.dynamics.rigid_body.robot_dynamics import RobotDynamics


def _rk4_step_t(f, t, x, dt):
    """RK4 for x' = f(t, x) with an explicit time argument."""
    k1 = f(t, x)
    k2 = f(t + dt / 2.0, x + dt / 2.0 * k1)
    k3 = f(t + dt / 2.0, x + dt / 2.0 * k2)
    k4 = f(t + dt, x + dt * k3)
    return x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def simulate_chain_dynamics(chain, tau_fn, q0, qd0, duration, dt=1e-3):
    """Integrate the chain dynamics under ``tau_fn(t, q, qd) -> tau``.

    Returns ``(times, Q, Qd)`` arrays with Q / Qd shaped (N + 1, n).
    """
    if not isinstance(chain, RobotDynamics):
        chain = RobotDynamics(list(chain.links), gravity=tuple(chain.gravity))

    def f(t, x):
        q, qd = x[:chain.n], x[chain.n:]
        qdd = chain.forward_dynamics(q, qd, tau_fn(t, q, qd))
        return np.concatenate([qd, qdd])

    x = np.concatenate([np.asarray(q0, dtype=float),
                        np.asarray(qd0, dtype=float)])
    n_steps = max(1, int(round(duration / dt)))
    times = np.linspace(0.0, duration, n_steps + 1)
    states = np.zeros((n_steps + 1, x.size))
    states[0] = x
    for i in range(n_steps):
        x = _rk4_step_t(f, times[i], x, dt)
        states[i + 1] = x
    return times, states[:, :chain.n], states[:, chain.n:]


def simulate_free_fall(chain, q0, duration, dt=1e-3):
    """Zero-torque simulation (useful to check energy behaviour)."""
    return simulate_chain_dynamics(chain, lambda t, q, qd: np.zeros(chain.n),
                                   q0, np.zeros(chain.n), duration, dt)
