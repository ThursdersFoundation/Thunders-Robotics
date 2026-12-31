"""Tests for the localization subsystem."""
import math
import unittest

import numpy as np

from autonomous.localization import (ComplementaryFilter, ConstantVelocityKF,
                                     DeadReckoning, ExtendedKalmanFilter,
                                     ParticleFilter, Pose, PoseEstimator,
                                     Point2D, SensorFusion, Twist,
                                     UnicycleEKF, WheelOdometry,
                                     compose_poses, fuse_gaussians,
                                     inverse_pose, inverse_transform_point,
                                     normalize_angle, pose_from_se2,
                                     quaternion_from_yaw, rotation_matrix_2d,
                                     se2_matrix, transform_point,
                                     yaw_from_quaternion)
from autonomous.localization import LocalizationConfig, LocalizationManager


class TestOdometry(unittest.TestCase):
    def test_straight_line(self):
        odom = WheelOdometry(track_width=0.35)
        for _ in range(10):
            odom.update_wheel_distances(0.05, 0.05, dt=0.1)
        pose = odom.get_pose()
        self.assertAlmostEqual(pose.x, 0.5, delta=1e-9)
        self.assertAlmostEqual(pose.y, 0.0, delta=1e-9)
        self.assertAlmostEqual(pose.theta, 0.0, delta=1e-9)
        self.assertAlmostEqual(odom.distance_travelled, 0.5, delta=1e-9)

    def test_quarter_turn(self):
        track = 0.35
        odom = WheelOdometry(track_width=track)
        # Left wheel stopped, right wheel drives: circle of radius
        # `track`; quarter turn in small steps (midpoint integration
        # error shrinks quadratically with the step).
        steps = 50
        arc = (math.pi / 2 * track) / steps
        for _ in range(steps):
            odom.update_wheel_distances(0.0, arc)
        pose = odom.get_pose()
        self.assertAlmostEqual(pose.x, track / 2, delta=1e-4)
        self.assertAlmostEqual(pose.y, track / 2, delta=1e-4)
        self.assertAlmostEqual(pose.theta, math.pi / 2, delta=1e-9)

    def test_twist_integration_and_velocity(self):
        odom = WheelOdometry(track_width=0.5)
        odom.update_twist(Twist(1.0, 0.0), dt=1.0)
        self.assertAlmostEqual(odom.get_pose().x, 1.0, delta=1e-9)
        self.assertAlmostEqual(odom.get_velocity().linear, 1.0, delta=1e-9)

    def test_invalid_geometry(self):
        with self.assertRaises(ValueError):
            WheelOdometry(track_width=0.0)


class TestDeadReckoning(unittest.TestCase):
    def test_integration_and_drift(self):
        dr = DeadReckoning(sigma_v=0.1, sigma_w=0.1)
        for _ in range(100):
            dr.update(Twist(0.5, 0.0), 0.1)
        self.assertAlmostEqual(dr.get_pose().x, 5.0, delta=1e-9)
        self.assertGreater(dr.estimated_drift(), 0.0)
        self.assertTrue(dr.needs_correction(tolerance=0.05))
        self.assertGreater(dr.elapsed_time, 9.9)

    def test_rotation_only(self):
        dr = DeadReckoning()
        # w * dt * 10 steps = pi radians total.
        for _ in range(10):
            dr.update(Twist(0.0, math.pi), 0.1)
        theta_error = abs(normalize_angle(dr.get_pose().theta - math.pi))
        self.assertAlmostEqual(theta_error, 0.0, delta=1e-9)
        self.assertAlmostEqual(dr.get_pose().x, 0.0, delta=1e-9)


class TestCoordinateTransforms(unittest.TestCase):
    def test_roundtrip(self):
        pose = Pose(1.0, 2.0, 0.7)
        point = Point2D(3.0, -1.0)
        world = transform_point(pose, point)
        local = inverse_transform_point(pose, world)
        self.assertAlmostEqual(local.x, point.x, delta=1e-12)
        self.assertAlmostEqual(local.y, point.y, delta=1e-12)

    def test_se2_roundtrip_and_compose(self):
        pose = Pose(1, 2, 0.5)
        matrix = se2_matrix(pose)
        self.assertEqual(matrix.shape, (3, 3))
        restored = pose_from_se2(matrix)
        self.assertTrue(restored.is_close(pose, 1e-9, 1e-9))
        offset = Pose(0.5, 0.5, 0.3)
        composed = compose_poses(pose, offset)
        expected = pose_from_se2(se2_matrix(pose) @ se2_matrix(offset))
        self.assertTrue(composed.is_close(expected, 1e-9, 1e-9))

    def test_inverse(self):
        pose = Pose(2, -1, 1.2)
        back = compose_poses(pose, inverse_pose(pose))
        self.assertTrue(back.is_close(Pose(), 1e-9, 1e-9))

    def test_quaternion_yaw(self):
        for yaw in (0.0, 0.7, -2.2, math.pi):
            q = quaternion_from_yaw(yaw)
            error = abs(normalize_angle(yaw_from_quaternion(*q) - yaw))
            self.assertAlmostEqual(error, 0.0, delta=1e-9)

    def test_rotation_matrix(self):
        r = rotation_matrix_2d(math.pi / 2)
        v = r @ np.array([1.0, 0.0])
        self.assertAlmostEqual(v[0], 0.0, delta=1e-12)
        self.assertAlmostEqual(v[1], 1.0, delta=1e-12)


class TestKalmanFilter(unittest.TestCase):
    def test_converges_to_constant_velocity(self):
        kf = ConstantVelocityKF()
        truth = np.array([0.0, 0.0])
        velocity = np.array([1.0, 0.5])
        for k in range(40):
            kf.predict(0.1)
            truth = truth + velocity * 0.1
            kf.update_position(truth[0], truth[1])
        np.testing.assert_allclose(kf.position(), truth, atol=0.05)
        np.testing.assert_allclose(kf.velocity(), velocity, atol=0.1)

    def test_covariance_shrinks(self):
        kf = ConstantVelocityKF(initial_covariance=10.0)
        p0 = np.trace(kf.covariance)
        for _ in range(10):
            kf.predict(0.1)
            kf.update_position(0.0, 0.0)
        self.assertLess(np.trace(kf.covariance), p0)

    def test_generic_predict_update_shapes(self):
        kf = ConstantVelocityKF()
        state = kf.predict(0.1)
        self.assertEqual(state.shape, (4,))
        state = kf.update_position(0.0, 0.0)
        self.assertEqual(state.shape, (4,))


class TestEKF(unittest.TestCase):
    def test_predict_matches_unicycle(self):
        # v=1, w=pi/2 for 1 s: quarter circle of radius v/w = 2/pi.
        ekf = UnicycleEKF(initial_xy=(0, 0), initial_theta=0)
        ekf.predict_odometry(v=1.0, w=math.pi / 2, dt=1.0)
        pose = ekf.pose()
        self.assertAlmostEqual(pose.x, 2 / math.pi, delta=1e-9)
        self.assertAlmostEqual(pose.y, 2 / math.pi, delta=1e-9)
        self.assertAlmostEqual(pose.theta, math.pi / 2, delta=1e-9)

    def test_position_fix_reduces_uncertainty(self):
        ekf = UnicycleEKF()
        ekf.predict_odometry(0.5, 0.1, 1.0)
        before = ekf.position_uncertainty
        ekf.update_position(0.5, 0.05, sigma=0.05)
        self.assertLess(ekf.position_uncertainty, before)
        self.assertLess(abs(ekf.pose().x - 0.5), 0.1)

    def test_landmark_update(self):
        ekf = UnicycleEKF(initial_xy=(0, 0), initial_theta=0.0)
        landmark = (2.0, 0.0)
        for _ in range(5):
            ekf.predict_odometry(0.0, 0.0, 0.1)
            ekf.update_landmark(measured_range=2.0, measured_bearing=0.0,
                                landmark_xy=landmark)
        pose = ekf.pose()
        self.assertLess(abs(pose.x), 0.05)  # stays at the origin
        self.assertLess(abs(pose.y), 0.05)
        # Uncertainty shrinks (a landmark dead ahead constrains x
        # strongly; the y/theta direction only weakly - that is correct
        # behaviour, so the bound is generous).
        self.assertLess(ekf.position_uncertainty, 0.45)

    def test_generic_ekf_requires_matching_shapes(self):
        ekf = ExtendedKalmanFilter([0, 0], np.eye(2) * 0.1)
        with self.assertRaises(ValueError):
            ExtendedKalmanFilter([0, 0], np.eye(3))


class TestParticleFilter(unittest.TestCase):
    def test_converges_with_position_fixes(self):
        pf = ParticleFilter(num_particles=300, seed=11)
        pf.initialize_around(Pose(0, 0, 0), xy_std=0.5, theta_std=0.2)
        for _ in range(15):
            pf.predict(0.2, 0.0, 0.5)   # true motion: 0.1 m per step
            pf.update_with_position(0.1 * (_ + 1), 0.0, sigma=0.1)
        pose = pf.estimate_pose()
        self.assertLess(abs(pose.x - 1.5), 0.15)
        sx, sy = pf.spread()
        self.assertLess(sx + sy, 0.3)

    def test_resample_on_degeneracy(self):
        pf = ParticleFilter(num_particles=100, seed=3)
        pf.initialize_around(Pose())
        pf.weights = np.array([0.99] + [0.01 / 99] * 99)
        pf._normalize_weights()
        self.assertLess(pf.effective_sample_size(), 50)
        pf.resample()
        self.assertAlmostEqual(pf.effective_sample_size(), 100.0, delta=1.0)

    def test_requires_initialisation(self):
        pf = ParticleFilter(num_particles=10)
        with self.assertRaises(RuntimeError):
            pf.predict(0.1, 0.0, 0.1)

    def test_uniform_init(self):
        pf = ParticleFilter(num_particles=200, seed=5)
        pf.initialize_uniform((0, 1), (0, 1))
        xs = pf.particles[:, 0]
        self.assertGreaterEqual(xs.min(), 0.0)
        self.assertLessEqual(xs.max(), 1.0)


class TestSensorFusion(unittest.TestCase):
    def test_fuse_gaussians(self):
        mean, cov = fuse_gaussians(
            [np.array([0.0, 0.0]), np.array([2.0, 0.0])],
            [np.eye(2) * 1.0, np.eye(2) * 0.25])
        # Inverse-variance weighting: closer to the certain sensor.
        self.assertAlmostEqual(mean[0], 1.6, delta=1e-9)
        self.assertLess(cov[0, 0], 0.25)

    def test_sensor_fusion_registry(self):
        fusion = SensorFusion(sensor_timeout=10.0)
        fusion.update("gps", 1.0, 1.0, sigma=0.2)
        fusion.update("mocap", 1.4, 1.0, sigma=0.2)
        point, cov = fusion.fused_position(confidence=1.0)
        self.assertAlmostEqual(point.x, 1.2, delta=1e-9)
        self.assertLessEqual(cov[0, 0], 0.04 + 1e-9)
        self.assertEqual(sorted(fusion.active_sensors()),
                         ["gps", "mocap"])
        fusion.expire("gps")
        self.assertEqual(fusion.active_sensors(), ["mocap"])

    def test_complementary_filter(self):
        cf = ComplementaryFilter(alpha=0.9)
        cf.update_gyro(0.1, 0.1)          # integrate
        cf.update_absolute(math.pi / 2)   # correct toward the truth
        self.assertLess(cf.heading, math.pi / 2)
        self.assertGreater(cf.heading, 0.0)

    def test_fusion_needs_live_sensors(self):
        fusion = SensorFusion(sensor_timeout=0.0)
        fusion.update("old", 0, 0, timestamp=0.0)
        with self.assertRaises(RuntimeError):
            fusion.fused_position(now=10.0)


class TestPoseEstimator(unittest.TestCase):
    def test_prefers_fresh_low_covariance(self):
        est = PoseEstimator(source_timeout=10.0)
        est.update("odom", Pose(1, 1, 0), timestamp=5.0, covariance=0.5)
        est.update("slam", Pose(2, 2, 0), timestamp=5.5, covariance=0.1)
        self.assertEqual(est.get_best_source(now=5.6), "slam")
        pose = est.get_pose(now=5.6)
        self.assertAlmostEqual(pose.x, 2.0, delta=1e-9)

    def test_expires_stale_sources(self):
        est = PoseEstimator(source_timeout=1.0)
        est.update("odom", Pose(1, 1, 0), timestamp=0.0)
        self.assertIsNone(est.get_pose(now=5.0))

    def test_extrapolation(self):
        import time as _time
        est = PoseEstimator(source_timeout=5.0)
        now = _time.time()
        est.update("odom", Pose(1, 1, 0), timestamp=now, covariance=0.1)
        est.update_twist(Twist(1.0, 0.0))
        future = est.extrapolate(1.0)
        self.assertAlmostEqual(future.x, 2.0, delta=1e-9)

    def test_rejects_negative_covariance(self):
        est = PoseEstimator()
        with self.assertRaises(ValueError):
            est.update("bad", Pose(), covariance=-1.0)


class TestLocalizationManager(unittest.TestCase):
    def test_ekf_backend(self):
        mgr = LocalizationManager(LocalizationConfig(estimator="ekf"))
        mgr.reset(Pose())
        for _ in range(10):
            mgr.update_odometry(0.5, 0.0, 0.1)
        self.assertAlmostEqual(mgr.get_pose().x, 0.5, delta=0.05)
        self.assertEqual(mgr.backend, "ekf")
        self.assertAlmostEqual(mgr.get_twist().linear, 0.5)

    def test_particle_backend(self):
        cfg = LocalizationConfig(estimator="particle", num_particles=200,
                                 seed=2)
        mgr = LocalizationManager(cfg)
        mgr.reset(Pose())
        for k in range(100):               # 1 m of travel at 0.1 m/s
            mgr.update_odometry(0.1, 0.0, 0.1)
            mgr.update_position_fix(0.001 * (k + 1), 0.0, sigma=0.05)
        self.assertLess(abs(mgr.get_pose().x - 1.0), 0.1)

    def test_dead_reckoning_backend(self):
        mgr = LocalizationManager(
            LocalizationConfig(estimator="dead_reckoning"))
        mgr.update_odometry(1.0, 0.0, 1.0)
        self.assertAlmostEqual(mgr.get_pose().x, 1.0, delta=1e-9)
        self.assertGreater(mgr.get_uncertainty(), 0.0)

    def test_unknown_backend(self):
        with self.assertRaises(ValueError):
            LocalizationManager(LocalizationConfig(estimator="magic"))

    def test_landmark_correction(self):
        mgr = LocalizationManager(LocalizationConfig(estimator="ekf"))
        mgr.reset(Pose())
        for _ in range(5):
            mgr.update_odometry(0.0, 0.0, 0.1)
            mgr.update_landmark(2.0, 0.0, (2.0, 0.0))
        self.assertLess(mgr.get_uncertainty(), 0.45)
        self.assertLess(abs(mgr.get_pose().x), 0.05)


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
