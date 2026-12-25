# kinematics/configurations

Robot-agnostic configuration data shared with the rest of the library.

## Modules

- `joint_config.py` — `JointConfig` dataclass: positions / velocities /
  accelerations, clamping, interpolation, distance, random sampling.
- `robot_parameters.py` — physical parameters of the Thunders platforms:

| Parameter set | Description |
| --- | --- |
| `OmniBaseParams` | 4-wheel omni base: wheel radius 0.05 m, base radius 0.185 m, rollers at 45/135/225/315 deg |
| `DiffDriveParams` | differential drive: r = 0.06 m, wheel base 0.30 m |
| `thunders_arm_6dof()` | 6-DoF arm, spherical wrist (axes 4-5-6 intersect), DH + mass properties |
| `thunders_arm_joint_limits()` | per-joint position limits |

## Example

```python
from robotics.kinematics.configurations.robot_parameters import (
    thunders_arm_6dof, THUNDERS_OMNI_BASE)

links = thunders_arm_6dof()
print(THUNDERS_OMNI_BASE.wheel_unit_vectors.shape)   # (4, 2)
```
