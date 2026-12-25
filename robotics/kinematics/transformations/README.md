# kinematics/transformations

Spatial maths used by every kinematics / dynamics / navigation module.

## Modules

| Module | Contents |
| --- | --- |
| `rotation_matrix.py` | Rodrigues axis-angle <-> SO(3), RPY (ZYX intrinsic), log map `rotation_vector`, geodesic distance, slerp-based interpolation |
| `quaternion.py` | Hamilton (w, x, y, z) algebra, rotate vector, matrix <-> quaternion, slerp with shortest-path handling, angular-velocity integration |
| `homogeneous_transform.py` | SE(3) build/inverse/compose, point and pose application, 6x6 adjoint, wrench transformation, 6-DoF pose error |
| `euler_angles.py` | RPY <-> matrix, body-rate <-> Euler-rate map (gimbal-lock guard), ZYZ Euler extraction/composition |
| `coordinate_transform.py` | `FrameTree`: named frames, `lookup(a, b)`, point/pose conversion between arbitrary frames |

## Conventions

- Quaternion order: **(w, x, y, z)** everywhere.
- RPY means yaw-pitch-roll applied as `R = Rz(yaw) Ry(pitch) Rx(roll)`.
- `pose_error` returns `[dx, dy, dz, rx, ry, rz]` with the rotation part as
  the axis-angle log vector - this is the residual consumed by the IK solvers.

## Example

```python
from robotics.kinematics.transformations.rotation_matrix import from_axis_angle, to_axis_angle
from robotics.kinematics.transformations.quaternion import from_rotation_matrix, rotate_vector

R = from_axis_angle([0, 0, 1], 1.5)
q = from_rotation_matrix(R)
print(rotate_vector(q, [1, 0, 0]))   # [~0.07, ~0.997, 0]
```
