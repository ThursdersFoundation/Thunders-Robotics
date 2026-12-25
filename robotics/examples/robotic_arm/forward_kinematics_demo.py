#!/usr/bin/env python3
"""Thunders 6-DoF arm: forward kinematics tour.

Prints the end-effector pose for a set of joint configurations, the frame
origin chain and a Monte-Carlo workspace reach estimate.

Run:  python3 robotics/examples/robotic_arm/forward_kinematics_demo.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

import numpy as np

from robotics.kinematics.configurations.robot_parameters import (
    thunders_arm_6dof,
)
from robotics.kinematics.forward_kinematics import (
    end_effector_pose,
    forward_kinematics,
    link_origins,
)
from robotics.kinematics.forward.forward_position import workspace_reach

LINKS = thunders_arm_6dof()


def main():
    configurations = {
        "home (straight up)": [0.0] * 6,
        "shoulder fwd 30 deg": [0.0, 0.52, 0.0, 0.0, 0.0, 0.0],
        "elbow bent 45 deg": [0.0, 0.0, 0.79, 0.0, 0.0, 0.0],
        "yaw 90 + reach": [1.57, 0.4, 0.6, 0.0, -0.5, 0.2],
    }
    for name, q in configurations.items():
        T = end_effector_pose(LINKS, q)
        x, y, z = T[:3, 3]
        print(f"{name:22s} -> EE at ({x:+.3f}, {y:+.3f}, {z:+.3f}) m")

    print("\nframe origin chain for the 'elbow bent' pose:")
    origins = link_origins(LINKS, [0.0, 0.0, 0.79, 0.0, 0.0, 0.0])
    for i, p in enumerate(origins):
        print(f"  frame {i}: {np.round(p, 3)}")

    reach = workspace_reach(LINKS, n_samples=4000,
                            rng=np.random.default_rng(0))
    print(f"\nMonte-Carlo reach estimate: {reach:.3f} m "
          "(random joint samples)")


if __name__ == "__main__":
    main()
