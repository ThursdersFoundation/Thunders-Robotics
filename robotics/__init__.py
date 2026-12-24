"""Thunders Robotic robotics algorithms library.

Pure-python (numpy) implementations of the core robotics algorithms used
across the Thunders projects: kinematics, dynamics, navigation, control,
plus the shared math and utility toolbox in ``robotics.common``.

Package layout::

    robotics/
    |-- kinematics/    FK, IK, Jacobians, transforms, robot configurations
    |-- dynamics/      rigid-body dynamics, forces, motor models, simulation
    |-- navigation/    path planning, obstacle avoidance, localization, mapping
    |-- control/       PID, MPC, trajectory, adaptive, state feedback, safety
    |-- common/        linear algebra, numerics, geometry, validation, units
    |-- tests/         unit / integration / simulation test-suites
    |-- examples/      runnable demos (mobile robot, robotic arm)
    |-- docs/          architecture and per-domain documentation
"""

__version__ = "0.1.0"
__all__ = ["__version__"]
