#!/usr/bin/env python3
"""Thunders mobile robot demo: plan -> follow -> estimate.

Pipeline: A* plans around a wall, the trapezoidal profile times it, pure
pursuit steers a differential-drive kinematic model, wheel odometry dead
reckons and the PoseEKF fuses noisy GPS-style fixes.

Run:  python3 robotics/examples/mobile_robot/differential_drive.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

import numpy as np

from robotics.control.trajectory import TrapezoidalProfile
from robotics.navigation.localization import DiffDriveOdometry, PoseEKF
from robotics.navigation.path_planning import GridPlanner
from robotics.navigation.route_management import PurePursuit


def main():
    # world: 4 m x 4 m with a wall across the middle
    grid = np.zeros((40, 40))
    grid[18:22, 6:32] = 1
    planner = GridPlanner(grid, origin=(-2.0, -2.0), resolution=0.1,
                          inflate_cells=2)
    path = planner.plan((-1.5, -1.5), (1.5, 1.5))
    if path is None:
        raise SystemExit("no path found")
    print(f"planned {len(path)} waypoints, "
          f"{np.linalg.norm(np.diff(path, axis=0), axis=1).sum():.2f} m")

    profile = TrapezoidalProfile(
        float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()),
        v_max=0.6, a_max=0.4)
    print(f"planned duration {profile.total_time:.2f} s "
          f"({profile.shape} profile)")

    # thin the path for the follower
    dense = path[::max(1, len(path) // 20)]
    follower = PurePursuit(dense, lookahead=0.5, goal_tolerance=0.25,
                           nominal_speed=0.5, max_omega=1.8)
    odom = DiffDriveOdometry(wheel_base=0.30)
    ekf = PoseEKF(process_std=(0.05, 0.05, 0.10))
    true = np.array([dense[0][0], dense[0][1], 0.0])
    rng = np.random.default_rng(4)
    dt = 0.1
    for step in range(4000):
        cmd = follower.step([true[0], true[1], true[2]])
        if cmd is None:
            break
        v, omega = cmd
        # true unicycle motion
        true[0] += v * dt * np.cos(true[2])
        true[1] += v * dt * np.sin(true[2])
        true[2] += omega * dt
        # wheel speeds reproduce (v, omega); odometry sees noisy wheels
        vl = v - 0.5 * 0.30 * omega + 0.01 * rng.normal()
        vr = v + 0.5 * 0.30 * omega + 0.01 * rng.normal()
        odom.update(vl, vr, dt)
        ekf.predict(v, omega, dt)
        if step % 10 == 0:
            ekf.update_position(true[0] + rng.normal(0, 0.08),
                                true[1] + rng.normal(0, 0.08), std=0.08)
        ekf.update_heading(true[2] + rng.normal(0, 0.03), std=0.03)

    print(f"finished in {step * dt:.1f} s")
    print(f"true   end pose: {np.round(true, 3)}")
    print(f"odom   end pose: {np.round(odom.pose, 3)}")
    print(f"ekf    end pose: {np.round(ekf.pose, 3)}")
    print(f"odom error  : {np.linalg.norm(odom.pose[:2] - true[:2]):.3f} m")
    print(f"ekf   error : {np.linalg.norm(ekf.pose[:2] - true[:2]):.3f} m")


if __name__ == "__main__":
    main()
