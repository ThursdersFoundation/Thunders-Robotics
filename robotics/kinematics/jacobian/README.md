# kinematics/jacobian

Differential kinematics of the DH chain.

## Modules

- `jacobian_matrix.py` - `geometric_jacobian` (analytic, revolute chain),
  `numerical_jacobian` (finite-difference reference), Yoshikawa
  `manipulability`, `condition_number`.
- `jacobian_inverse.py` - damped pseudo-inverse (Singh-Kaplan),
  `solve_joint_velocities`, two-task `task_priority_stack`.
- `jacobian_transpose.py` - static force <-> torque conversion,
  `transpose_ik_step` for the classic transpose IK scheme.

## Notes

- The Jacobian maps joint velocities to the 6-vector twist
  `[v_ee; omega_ee]` of the end-effector origin expressed in the base frame.
- Near singularities use the damped inverse (``damping`` >= 0.01) instead of
  the raw pseudo-inverse; `manipulability` dropping towards 0 signals that a
  singularity is being approached.
