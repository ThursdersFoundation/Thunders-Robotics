# examples/robotic_arm

Runnable demos for the Thunders 6-DoF arm (parameters in
`robotics.kinematics.configurations.robot_parameters`).

- `forward_kinematics_demo.py` - end-effector poses for named joint
  configurations, the frame origin chain and a Monte-Carlo workspace reach.
- `inverse_kinematics_demo.py` - closed-form spherical-wrist IK verified by
  FK roundtrip, benchmarked against the numerical DLS solver.

```bash
python3 robotics/examples/robotic_arm/forward_kinematics_demo.py
python3 robotics/examples/robotic_arm/inverse_kinematics_demo.py
```
