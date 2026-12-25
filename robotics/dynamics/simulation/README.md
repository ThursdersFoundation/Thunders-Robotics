# dynamics/simulation

Simulation building blocks on top of the dynamics models.

## Modules

- `physics_model.py` - `Particle2D` and `RigidBody2D` with force callbacks
  and RK4 integration, quadratic `drag_force`.
- `dynamic_simulator.py` - `simulate_chain_dynamics`: integrates
  `tau = M(q) qdd + C(q, qd) qd + G(q)` under a torque callback using RK4;
  `simulate_free_fall` helper.
- `motion_simulation.py` - omni-base kinematic simulation with actuator lag
  and noise (`simulate_omni_motion`), omni inverse/forward wheel kinematics.

## Example

```python
from robotics.dynamics.simulation.dynamic_simulator import simulate_free_fall
from robotics.dynamics.rigid_body.robot_dynamics import RobotDynamics
from robotics.kinematics.configurations.robot_parameters import thunders_arm_6dof

chain = RobotDynamics(thunders_arm_6dof())
times, Q, Qd = simulate_free_fall(chain, q0=[0, -0.3, 0.4, 0, 0, 0],
                                  duration=2.0, dt=1e-3)
```
