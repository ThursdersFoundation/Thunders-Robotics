# dynamics/forces

Force/torque analysis for the Thunders platforms.

## Modules

- `torque_calculation.py` - gravity torques with payload, feed-forward
  dynamic torque `M qdd + C qd + G`, per-wheel tractive torque of the omni
  base (rolling resistance + incline).
- `force_analysis.py` - wrench composition about the origin, static
  equilibrium residual, minimum-norm vertical load distribution on the 4
  omni wheels with COM offset.
- `friction_model.py` - Coulomb/Stribeck/viscous joint friction (hard or
  smooth sign), rolling resistance, and a least-squares (Coulomb, viscous)
  identification routine.
