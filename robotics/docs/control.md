# Control

## PID family

The core `PID` uses derivative-on-measurement (no setpoint kick), an
optional derivative low-pass and two anti-windup modes:

- `clamping` — freeze the integrator while saturation would deepen;
- `back_calculation` — feed `kaw * (u_sat - u_unsat)` back into the
  integrator.

`PositionPID` adds velocity + gravity feed-forward; `CascadePID` wraps an
outer position loop (clamped to velocity limits) around an inner velocity
loop. Rule of thumb: tune the inner loop 3-5x faster than the outer.

## MPC

`LinearMPC` condenses the finite-horizon LQP into `min ||U||_H` with
prediction matrices `S`, `T`; the unconstrained sequence comes from a
Cholesky solve of the Hessian, and box constraints are enforced with
projected gradient refinement seeded by that solution. `NonlinearMPC` does
single shooting around any discrete `f(x, u)` with finite-difference
gradients. Both return the first control for receding-horizon use.

## Trajectories

Cubic/quintic polynomials with arbitrary boundary conditions, min-jerk
interpolation, a trapezoidal profile with triangular fallback, a
waypoint-to-waypoint generator (segment durations from the profile, per-axis
quintics) and a PD + feed-forward tracking controller.

## Adaptive and state feedback

`MRACFirstOrder` implements the MIT rule for `x_dot = -a_p x + b_p u` with
control `u = theta_r r + theta_x x` and `e = x_m - x`; it guarantees
*tracking* convergence (not parameter convergence). `GainScheduler`
interpolates gain vectors over operating points. `ackermann_poles` places
SISO poles (K returned as shape (1, n)); `lqr_gain` iterates the discrete
Riccati equation (scalar case matches the closed form
`p = (q + sqrt(q^2 + 4qr)) / 2`); `LuenbergerObserver` uses the dual pole
placement — the plant must be simulated with the same Euler step the
observer assumes.

## Safety

The mandatory pipeline before anything reaches hardware:

```
validate_twist -> EmergencyStop.gate -> RateLimiter -> wheel inverse kinematics
```

`EmergencyStop` is a latched state machine (NORMAL / SOFT_STOP / HARD_STOP)
with a command watchdog that auto-triggers a soft stop on command loss;
hard stops require an explicit operator `reset()`.
