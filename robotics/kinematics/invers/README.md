# kinematics/inverse

Inverse kinematics in three flavours.

## Modules

- `numerical_ik.py` - `solve_ik_gauss_newton` (finite-difference Jacobian on
  the 6-vector pose error) and `solve_ik_dls` (damped least squares with the
  analytic geometric Jacobian). Both return an `IKResult` with convergence
  diagnostics and error history.
- `analytical_ik.py` - `solve_ik_analytical`: closed-form solution for the
  Thunders 6-DoF arm using the wrist-centre decoupling (position -> planar 2R
  law of cosines; orientation -> ZYZ decomposition of R36). Two elbow
  branches ("up" / "down").
- `jacobian_ik.py` - `solve_ik_pseudo_inverse` and `solve_ik_nullspace`
  (redundancy resolved towards a rest posture through the null-space
  projector).

## Choosing a solver

| Situation | Solver |
| --- | --- |
| Thunders 6-DoF arm, target known reachable | `analytical_ik` (instant, exact) |
| Generic DH chain, seed close to solution | `numerical_ik.solve_ik_dls` |
| Redundant chain / joint-limit avoidance | `jacobian_ik.solve_ik_nullspace` |
| Tracking a trajectory online | pseudo-inverse variants (warm start from the previous q) |

All solvers minimise the pose error `[dp; axis-angle(R error)]` produced by
`homogeneous_transform.pose_error`.
