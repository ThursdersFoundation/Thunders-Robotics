# dynamics/identification

Turning measurements into model parameters.

## Modules

- `parameter_estimation.py` - friction parameters `(Fc, Fv)` with RMSE/R^2,
  inertia from torque-acceleration pairs, gravity-model scale factor,
  generic `fit_statistics`.
- `system_identification.py` - step-response metrics (rise/settling/
  overshoot), first-order fit (63.2% seed + log-domain refinement),
  second-order `(zeta, omega_n)` from overshoot/peak time, analytic
  response generator for validation.

## Workflow

1. Excite one joint at a time with slow ramps (friction) or steps (order).
2. Run `estimate_friction_parameters` / `fit_first_order` / `fit_second_order`.
3. Validate by re-simulating (`dynamics.simulation`) and comparing with
   `fit_statistics`.
