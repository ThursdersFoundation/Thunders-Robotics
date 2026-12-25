# robotics/kinematics

Kinematics layer: forward and inverse position/orientation, differential
kinematics (Jacobians), spatial transformations and the Thunders robot
parameter sets.

## Layout

| Entry | Contents |
| --- | --- |
| `forward/` | DH forward kinematics, position and orientation helpers |
| `inverse/` | numerical (Gauss-Newton, DLS), analytical (spherical wrist), null-space IK |
| `jacobian/` | geometric Jacobian, damped pseudo-inverse, transpose methods |
| `transformations/` | rotations, quaternions, SE(3), Euler angles, frame trees |
| `configurations/` | `JointConfig`, Thunders omni base / diff drive / 6-DoF arm parameters |
| `forward_kinematics.py` | facade re-exporting `forward/` |
| `inverse_kinematics.py` | facade re-exporting `inverse/` |

## Typical flow

```python
from robotics.kinematics.configurations.robot_parameters import thunders_arm_6dof
from robotics.kinematics.inverse_kinematics import solve_ik_analytical
from robotics.kinematics.forward_kinematics import end_effector_pose
from robotics.kinematics.transformations.homogeneous_transform import make_transform
from robotics.kinematics.transformations.rotation_matrix import from_rpy

links = thunders_arm_6dof()
target = make_transform(from_rpy(0.0, 1.5708, 0.0), [0.45, 0.0, 0.35])
result = solve_ik_analytical(links, target)
assert result.converged
T = end_effector_pose(links, result.q)      # ~= target
```
