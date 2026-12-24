# Thunders Robotic — robotics library

Pure-python (numpy) implementations of the robotics algorithms used across
the Thunders projects: kinematics, dynamics, navigation and control, plus
the shared toolbox and a full pytest suite. No ROS, no scipy — everything
runs on Python >= 3.9 with numpy only.

## Layout

```
robotics/
├── kinematics/
│   ├── forward/            DH FK, position/orientation helpers
│   ├── inverse/            numerical, analytical (spherical wrist), null-space IK
│   ├── jacobian/           geometric Jacobian, damped inverse, transpose methods
│   ├── transformations/    rotations, quaternions, SE(3), Euler, frame tree
│   ├── configurations/     JointConfig, Thunders omni/diff-drive/arm parameters
│   ├── forward_kinematics.py   facade (re-exports forward/)
│   ├── inverse_kinematics.py   facade (re-exports inverse/)
│   └── README.md
├── dynamics/
│   ├── rigid_body/         SerialChain M/C/G, RobotDynamics, inertia primitives
│   ├── forces/             torque requirements, wrench analysis, friction
│   ├── motors/             DC / servo / stepper models, gearbox, thermal sizing
│   ├── simulation/         RK4 physics, chain simulator, omni motion sim
│   ├── identification/     parameter estimation, system identification
│   ├── robot_dynamics.py   facade
│   └── README.md
├── navigation/
│   ├── path_planning/      A*, Dijkstra, RRT, RRT*, GridPlanner
│   ├── obstacle_avoidance/ potential fields, velocity obstacles, DWA
│   ├── localization/       odometry, particle filter, EKF, MCL
│   ├── mapping/            occupancy grid, ray casting, EKF-SLAM, point clouds
│   ├── route_management/   waypoints, route optimizer, pure pursuit
│   ├── sensors/            lidar / IMU / GPS processing, fusion
│   ├── path_planning.py / obstacle_avoidance.py / localization.py   facades
│   └── README.md
├── control/
│   ├── pid/                core PID + position/velocity/cascade
│   ├── mpc/                LinearMPC, NonlinearMPC, box constraints
│   ├── trajectory/         polynomials, profiles, generator, tracking
│   ├── adaptive/           MRAC, gain scheduling
│   ├── feedback/           pole placement, LQR, observer
│   ├── safety/             limits, emergency stop, command validation
│   ├── pid.py / mpc.py / trajectory_control.py   facades
│   └── README.md
├── common/
│   ├── math/               linear algebra, numerical methods, geometry
│   ├── utilities/          validation, units, logging
│   └── README.md
├── tests/                  pytest suite (unit / integration / simulation)
├── examples/               mobile_robot + robotic_arm demos
├── docs/                   architecture and per-domain deep dives
├── __init__.py             package marker + version
├── requirements.txt        numpy, pytest
├── pyproject.toml          installable as "thunders-robotics"
├── pytest.ini              testpaths + pythonpath config
└── .gitignore
```

Some sub-directories and their same-named facade modules coexist (e.g.
`control/pid/` and `control/pid.py`): the package exposes the identical
re-export API, so `from robotics.control.pid import PID` always works.

## Quick start

```bash
cd robotics
pip install -r requirements.txt      # numpy + pytest

python -m pytest                     # 138 tests, all green
python ../robotics/examples/robotic_arm/inverse_kinematics_demo.py
python examples/mobile_robot/differential_drive.py
```

Install as a package (optional):

```bash
pip install ..                       # from the monorepo root (pyproject scans robotics*)
```

or `pip install -e ../` for an editable install.

## Conventions

- SI units (m, kg, s, rad); quaternions in (w, x, y, z) order.
- Rotations are 3x3 SO(3) matrices; poses are 4x4 homogeneous transforms.
- Every algorithm is deterministic under a seeded `numpy.random.default_rng`.
- Public facades re-export the sub-package APIs; import either way.

## Status

| Suite | Tests |
| --- | --- |
| `tests/unit` | kinematics, dynamics, navigation, control |
| `tests/integration` | kinematics<->dynamics, planning->following, sensor fusion |
| `tests/simulation` | closed-loop motion, planning + avoidance safety |

Run `python -m pytest` from this directory; the full suite finishes in
about a minute.
