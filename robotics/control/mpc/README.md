# control/mpc

Model predictive control in two flavours.

## Modules

- `mpc_constraints.py` - `BoxConstraints` (projection, feasibility, total
  violation) shared by both solvers.
- `linear_mpc.py` - `LinearMPC`: batched finite-horizon LQP. Builds the
  `S`/`T` prediction matrices once, solves the unconstrained sequence via a
  Cholesky factorisation of the condensed Hessian, then refines with
  projected gradient steps when box constraints are active.
- `nonlinear_mpc.py` - `NonlinearMPC`: single shooting around any discrete
  nonlinear `f(x, u)`, finite-difference gradient, projected descent.

## Notes

- Stage cost `x'Qx + u'Ru`; the terminal stage reuses `Q`.
- `compute_control` returns the first control (receding horizon usage:
  re-solve every cycle with the fresh measurement).
- The linear solver is deterministic and fast (pre-factorised); the
  nonlinear one costs `O(iters * (N*nu) * rollouts)` - keep horizons small.
