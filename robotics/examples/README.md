# robotics/examples

Self-contained runnable demos. Each script bootstraps `sys.path` so it works
directly from a repository checkout (no install required).

| Demo | Modules exercised |
| --- | --- |
| `mobile_robot/differential_drive.py` | path_planning, route_management, trajectory profile, localization (odom + EKF) |
| `robotic_arm/forward_kinematics_demo.py` | configurations, forward kinematics, workspace estimate |
| `robotic_arm/inverse_kinematics_demo.py` | analytical + numerical IK, FK verification |
