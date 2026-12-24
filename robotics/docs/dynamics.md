# Dynamics

## Joint-space model

`tau = M(q) qdd + C(q, qd) qd + G(q)`

- **M(q)** is assembled from per-link COM Jacobians:
  `M = sum m_i Jv_i^T Jv_i + Jw_i^T R_i I_i R_i^T Jw_i` — exact for rigid
  links, O(n) Jacobian evaluations per call.
- **C(q, qd)** comes from Christoffel symbols of the first kind
  (`c_ijk = 1/2 (dM_jk/dq_i + dM_ji/dq_k - dM_ik/dq_j)`), with `dM/dq`
  obtained by central differences. The implementation is validated by the
  passivity property `x^T (dM/dt - 2C) x = 0` (numerically < 1e-6) and
  against the analytic 2-link arm.
- **G(q)** is exact: `G = sum m_i Jv_i^T g_up`, equivalent to the gradient
  of `sum m g h`.

## Properties verified by tests

| Property | Tolerance |
| --- | --- |
| `M` symmetric positive definite | exact symmetry |
| `G` = finite-difference gradient of potential energy | < 1e-5 |
| `dM/dt - 2C` skew-symmetric | < 1e-6 |
| inverse/forward dynamics roundtrip | < 1e-10 |
| free-fall energy conservation (RK4, dt = 1 ms) | < 1e-3 over 2 s |

## Motors and forces

`DCMotor` integrates electrical + mechanical first-order dynamics (RK4) and
provides analytic `steady_state_speed`, stall torque and the torque-speed
line. `ServoMotorModel` is a rate-limited second-order closed loop;
`StepperMotor` offers microstepping geometry and an interpolated pull-out
envelope. Gearboxes map torque/speed/inertia with efficiency; thermal
sizing uses RMS torque against a continuous rating.

`forces/` adds wheel tractive torque (rolling resistance + incline), wrench
composition, a minimum-norm 4-wheel load distribution, and Stribeck
friction with a least-squares identification routine.
