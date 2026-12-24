# control/safety

The last line of defence between controllers and hardware.

## Modules

- `control_limits.py` - `ControlLimits` dataclass, scalar clamping, vector
  euclidean rate limiting, stateful `RateLimiter`.
- `emergency_stop.py` - `EmergencyStop`: NORMAL / SOFT_STOP / HARD_STOP
  states, reason log, command watchdog (auto soft-stop on command loss),
  gating to zero output, soft release vs operator reset.
- `command_validation.py` - `validate_twist` (finite check, limits, accel
  jump limit, deadman zero) and `sanitize_joint_command` (limits + step
  rate limit).

## Pipeline

```
controller output -> validate_twist -> EmergencyStop.gate -> RateLimiter -> motors
```
