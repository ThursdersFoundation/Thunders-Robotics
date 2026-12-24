# robotics/common — shared toolbox

Foundation used by every other sub-package. Pure numpy, no ROS, no scipy.

## math/

| Module | Contents |
| --- | --- |
| `linear_algebra.py` | `skew`/`skew_inverse`, elementary rotations, `is_rotation_matrix`, `project_to_so3`, `homogeneous` |
| `numerical_methods.py` | central-difference Jacobians, Newton root finding, Gauss-Newton + Levenberg damping, Armijo line search, RK4 integration, normal-equation least squares |
| `geometry.py` | angle wrapping, `Pose2D`, point/segment/path distances, path resampling |

## utilities/

| Module | Contents |
| --- | --- |
| `validation.py` | shape / finite / range guards raising descriptive `ValueError`s, twist validity check |
| `units.py` | deg-rad, rpm-rad/s, mm-m, g-kg conversions, `G_ACCEL` |
| `logging_config.py` | namespaced `thunders.*` loggers, idempotent setup |

## Conventions

- Angles in radians, lengths in metres, masses in kilograms.
- Rotations are right-handed 3x3 SO(3) matrices; poses are 4x4 transforms.
- Vectors are 1-D numpy arrays; Jacobians are (m x n) numpy arrays.
