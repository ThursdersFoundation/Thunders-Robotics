# control/feedback

Classical state-space control.

## Modules

- `state_feedback.py` - controllability checks, `ackermann_poles` pole
  placement, RK4 closed-loop simulation.
- `lqr.py` - discrete ARE fixed-point iteration + `lqr_gain`.
- `observer.py` - dual pole-placement observer gain and a discrete
  `LuenbergerObserver` with innovation form.

## Verified in tests

- `eig(A - BK)` matches the requested poles.
- The scalar DARE (A = B = 1) matches the closed form
  ``p = (q + sqrt(q^2 + 4 q r)) / 2``; the closed loop of the (discretised)
  double integrator is stable under the LQR gain.
- Observer error decays to zero with the placed error poles (the plant must
  be simulated with the same Euler step the observer assumes).
