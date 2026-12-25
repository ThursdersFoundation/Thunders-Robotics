#!/usr/bin/env python3
"""Thunders 6-DoF arm: inverse kinematics demo.

Solves the closed-form (spherical wrist) IK for several targets, verifies
each with forward kinematics and compares against the numerical DLS solver
from a random seed.

Run:  python3 robotics/examples/robotic_arm/inverse_kinematics_demo.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

import numpy as np

from robotics.kinematics.configurations.robot_parameters import thunders_arm_6dof
from robotics.kinematics.forward_kinematics import end_effector_pose
from robotics.kinematics.inverse_kinematics import (
    solve_ik_analytical,
    solve_ik_dls,
)
from robotics.kinematics.transformations.homogeneous_transform import (
    make_transform,
)
from robotics.kinematics.transformations.rotation_matrix import from_rpy

LINKS = thunders_arm_6dof()


def main():
    targets = [
        ("reach forward", make_transform(from_rpy(0, 1.57, 0),
                                         [0.40, 0.00, 0.35])),
        ("reach right", make_transform(from_rpy(0.3, 1.2, 0.4),
                                       [0.15, 0.35, 0.45])),
        ("reach left-down", make_transform(from_rpy(-0.4, 1.0, -0.6),
                                           [-0.20, -0.30, 0.30])),
    ]
    rng = np.random.default_rng(3)
    for name, target in targets:
        res = solve_ik_analytical(LINKS, target)
        T = end_effector_pose(LINKS, res.q)
        pos_err = float(np.linalg.norm(T[:3, 3] - target[:3, 3]))
        print(f"{name:14s} converged={res.converged} "
              f"pos_err={pos_err:.2e} q={np.round(res.q, 3)}")

        numerical = solve_ik_dls(LINKS, target,
                                 rng.uniform(-0.3, 0.3, 6))
        print(f"{'':14s} DLS converged={numerical.converged} "
              f"after {numerical.iterations} iterations "
              f"(err={numerical.error_norm:.2e})")


if __name__ == "__main__":
    main()
