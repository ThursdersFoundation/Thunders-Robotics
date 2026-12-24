# control/adaptive

Controllers that adjust themselves.

## Modules

- `adaptive_control.py` - `MRACFirstOrder`: MIT-rule adaptive control for a
  first-order plant with unknown `a_p, b_p`; tracks the built-in reference
  model; `recent_rms_error` for convergence monitoring.
- `gain_scheduling.py` - `GainScheduler`: ordered operating points with
  linearly interpolated gain vectors (e.g. wheel-grip dependent PID gains).
