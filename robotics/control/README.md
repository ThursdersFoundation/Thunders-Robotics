# robotics/control

Control layer: PID structures, MPC, trajectory machinery, adaptive and
state-feedback controllers, and the safety gate.

## Layout

| Entry | Contents |
| --- | --- |
| `pid/` | core PID (anti-windup, derivative filter), position/velocity/cascade loops |
| `mpc/` | `LinearMPC` (condensed QP + projection), `NonlinearMPC` (shooting), `BoxConstraints` |
| `trajectory/` | quintic/cubic/min-jerk, trapezoid profile, multi-axis generator, tracking controller |
| `adaptive/` | MRAC (MIT rule), gain scheduling |
| `feedback/` | pole placement (Ackermann), LQR (DARE), Luenberger observer |
| `safety/` | limits, emergency stop, command validation |
| `pid.py`, `mpc.py`, `trajectory_control.py` | facade re-exports |

## Standard Thunders control stack

```
Nav2-ish (v, omega) -> safety.validate_twist -> safety.EmergencyStop.gate
                   -> control_limits.RateLimiter -> wheel inverse kinematics
                   -> velocity PID per wheel -> motor bridge
Arm joint motion  -> trajectory_generator -> trajectory_tracking
                   (+ gravity feed-forward from dynamics) -> joint PIDs
```
