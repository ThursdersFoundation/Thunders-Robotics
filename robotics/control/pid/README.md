# control/pid

PID structures used across the Thunders drives.

## Modules

- `pid.py` - the core `PID`: derivative on measurement (setpoint-kick free),
  optional derivative low-pass, two anti-windup strategies (integral
  clamping / back-calculation), output saturation.
- `position_pid.py` - `PositionPID` + velocity and gravity feed-forward.
- `velocity_pid.py` - PI-dominant `VelocityPID` for wheel speed loops.
- `cascade_pid.py` - `CascadePID`: position -> (clamped) velocity -> effort.

## Tuning notes

- Start with `ki = kd = 0`, raise `kp` to ~2x overshoot, then `ki` for the
  residual, then small `kd` for damping.
- For saturating axes prefer `back_calculation` with `kaw` ~ 1/Ki.
- The cascade outer loop must be tuned 3-5x slower than the inner loop.
