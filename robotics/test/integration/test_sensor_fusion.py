"""Integration: fused localisation must beat raw odometry."""
import numpy as np

from robotics.navigation.localization import DiffDriveOdometry, PoseEKF
from robotics.navigation.sensors import SensorFusion


def _run_motion(rng, use_pose_ekf):
    true = np.array([0.0, 0.0, 0.0])
    odom = DiffDriveOdometry(wheel_base=0.3)
    ekf = PoseEKF() if use_pose_ekf else None
    for k in range(80):
        v, omega = 0.25, 0.04
        # wheel speeds with noise -> odometry drifts
        vl = v - 0.015 * rng.normal()
        vr = v + 0.015 * rng.normal()
        odom.update(vl, vr, 0.1)
        true[0] += v * 0.1 * np.cos(true[2])
        true[1] += v * 0.1 * np.sin(true[2])
        true[2] += omega * 0.1
        if use_pose_ekf:
            ekf.predict(0.25, omega, 0.1)
            if k % 8 == 0:
                ekf.update_position(true[0] + rng.normal(0, 0.06),
                                    true[1] + rng.normal(0, 0.06), std=0.06)
            ekf.update_heading(true[2] + rng.normal(0, 0.02), std=0.02)
    est = ekf.pose[:2] if use_pose_ekf else odom.pose[:2]
    return float(np.linalg.norm(est - true[:2]))


def test_fused_error_smaller_than_odometry():
    rng = np.random.default_rng(5)
    dead = _run_motion(rng, use_pose_ekf=False)
    fused = _run_motion(rng, use_pose_ekf=True)
    assert fused < dead


def test_sensor_fusion_stays_close():
    sf = SensorFusion(process_std=(0.06, 0.06, 0.12))
    rng = np.random.default_rng(9)
    true = np.array([0.0, 0.0, 0.0])
    for k in range(100):
        true[0] += 0.2 * 0.1 * np.cos(true[2])
        true[1] += 0.2 * 0.1 * np.sin(true[2])
        true[2] += 0.03
        sf.predict(0.2, 0.03, 0.1)
        if k % 5 == 0:
            sf.update_position(true[0] + rng.normal(0, 0.12),
                               true[1] + rng.normal(0, 0.12), std=0.12)
            sf.update_heading(true[2] + rng.normal(0, 0.03), std=0.03)
    assert float(np.linalg.norm(sf.pose[:2] - true[:2])) < 0.2
