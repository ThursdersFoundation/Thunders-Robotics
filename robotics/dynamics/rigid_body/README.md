# dynamics/rigid_body

Joint-space dynamics of the Thunders arm (and any standard-DH revolute
chain): ``tau = M(q) qdd + C(q, qd) qd + G(q)``.

## Modules

| Module | Contents |
| --- | --- |
| `rigid_body_dynamics.py` | box/cylinder inertia tensors, Steiner theorem, angular momentum, Euler equations, rotational KE |
| `mass_matrix.py` | `SerialChain` with per-link COM Jacobians; exact `M(q)` from `sum m Jv^T Jv + Jw^T I Jw`, kinetic/potential energy |
| `coriolis_matrix.py` | `C(q, qd)` from Christoffel symbols (numeric dM/dq); satisfies the passivity skew-symmetry |
| `gravity_compensation.py` | exact `G(q)` via COM Jacobians (+ payload variant) |
| `robot_dynamics.py` | `RobotDynamics`: `inverse_dynamics`, `forward_dynamics`, `total_energy`, numeric dynamic regressor |

## Properties (verified in tests)

- `M` symmetric positive definite.
- `dM/dt - 2C` skew-symmetric (energy passivity).
- `G` equals the finite-difference gradient of `potential_energy`.
- With zero torque the simulated chain conserves total energy.
