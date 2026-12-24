# Kinematics

## Forward kinematics

The arm is described with **standard DH parameters** `(a, alpha, d,
theta_offset)`; each joint uses `theta = q + theta_offset`, so `q = 0` is the
"arm straight up" home pose:

```python
from robotics.kinematics.forward_kinematics import end_effector_pose
from robotics.kinematics.configurations.robot_parameters import thunders_arm_6dof

T = end_effector_pose(thunders_arm_6dof(), [0.0] * 6)   # z = 0.80 m
```

The DH link transform is the classic `Rz(theta) Tz(d) Tx(a) Rx(alpha)`.

## Inverse kinematics

Three solvers share the `IKResult` diagnostics type:

- **analytical** (`inverse/analytical_ik.py`) - wrist-centre decoupling:
  1. `W = p_ee - d6 * z6` recovers the wrist centre;
  2. base yaw `theta1 = atan2(Wy, Wx)`;
  3. planar 2R by the law of cosines in the radial-vertical plane
     (`theta3 = +-acos(D)`, elbow up/down);
  4. wrist angles from a ZYZ decomposition of `R03^T R06`
     (the wrist DH makes `R36 = Rz(t4) Ry(-t5) Rz(t6)`).
- **numerical** (`inverse/numerical_ik.py`) - Gauss-Newton on the 6-vector
  pose error and damped least squares with the analytic Jacobian.
- **null-space** (`inverse/jacobian_ik.py`) - pseudo-inverse IK with a rest
  posture pulled through `(I - J+ J)`; damping and posture gain are annealed
  with the task error so convergence is not disturbed near the goal.

## Differential kinematics

`geometric_jacobian` builds columns `Jv_i = z_{i-1} x (p_ee - p_{i-1})`,
`Jw_i = z_{i-1}`; it is unit-tested against a central-difference Jacobian
whose angular rows use the small-angle log map `0.5 * skew_inverse(R - R^T)`
(arccos-based log maps lose precision for tiny angles).

## Transformations

Quaternion order is **(w, x, y, z)** throughout; RPY is ZYX intrinsic
(`R = Rz(yaw) Ry(pitch) Rx(roll)`); the Euler-rate map raises near gimbal
lock; `FrameTree.lookup(a, b)` composes both branches to the common root and
inverts the `b`-side chain.
