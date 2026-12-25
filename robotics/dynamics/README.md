# robotics/dynamics

Dynamics layer: rigid-body primitives, joint-space serial-chain dynamics,
force/torque analysis, actuator models, simulators and identification.

## Layout

| Entry | Contents |
| --- | --- |
| `rigid_body/` | `SerialChain` M/C/G machinery, `RobotDynamics`, inertia primitives |
| `forces/` | torque requirements, wrench composition, friction models |
| `motors/` | DC / servo / stepper models, gearbox + thermal sizing |
| `simulation/` | RK4 physics bodies, chain-dynamics simulator, omni motion sim |
| `identification/` | parameter estimation and system identification |
| `robot_dynamics.py` | facade re-exporting the chain-dynamics API |

## Conventions

- Torques in N m, inertias in kg m^2, gravity `(0, 0, -9.81)` m/s^2.
- All joint-space matrices are n x n numpy arrays; n is the chain length.
- The Christoffel-based `C(q, qd)` satisfies the standard passivity
  property, so energy-based checks in simulation are exact up to the RK4
  integration error.
