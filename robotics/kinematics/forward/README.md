# kinematics/forward

Forward kinematics of serial chains, described with **standard DH
parameters** `(a, alpha, d, theta_offset)` - the same rows stored in
`robotics.kinematics.configurations.robot_parameters.ArmLink`.

## Modules

- `forward_kinematics.py` - `dh_transform`, `forward_kinematics(links, q)`
  returning the list of cumulative 4x4 transforms, `end_effector_pose`,
  `link_origins`.
- `forward_position.py` - end-effector position, full origin chain,
  Monte-Carlo workspace reach estimate.
- `forward_orientation.py` - end-effector rotation, per-frame rotations,
  orientation error as an axis-angle log vector.

## Example

```python
from robotics.kinematics.forward.forward_kinematics import end_effector_pose
from robotics.kinematics.configurations.robot_parameters import thunders_arm_6dof

links = thunders_arm_6dof()
T = end_effector_pose(links, [0.0] * 6)     # home pose: arm straight up
print(T[:3, 3])                             # [0, 0, 0.15+0.35+0.30+0.10] roughly
```

The theta offset of the shoulder link (pi/2) makes `q = 0` the "arm straight
up" home configuration.
