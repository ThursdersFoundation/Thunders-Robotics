#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Host-runnable tests for the pure sensor math: the 2D EKF in ekf_core.py
# and the NMEA GGA parser in gps_node (imported without ROS side effects).

"""Tests for thunders_sensors: EKF math and NMEA parsing."""

import math
import unittest

from thunders_sensors.ekf_core import Pose2DEKF, wrap_angle


class TestWrapAngle(unittest.TestCase):
    def test_wraps_into_range(self):
        self.assertAlmostEqual(wrap_angle(math.pi + 0.1), -math.pi + 0.1)
        self.assertAlmostEqual(wrap_angle(-math.pi - 0.1), math.pi - 0.1)
        self.assertAlmostEqual(wrap_angle(0.0), 0.0)


class TestPose2DEKF(unittest.TestCase):
    def test_straight_line_prediction(self):
        ekf = Pose2DEKF()
        # 0.5 m/s forward for 2 s in 0.1 s steps -> x ~= 1.0, y ~= 0.
        for _ in range(20):
            ekf.predict(0.5, 0.0, 0.0, 0.1)
        self.assertAlmostEqual(ekf.x, 1.0, places=6)
        self.assertAlmostEqual(ekf.y, 0.0, places=6)

    def test_rotation_prediction(self):
        ekf = Pose2DEKF()
        # Pure yaw drift must not move the position.
        ekf.predict(0.0, 0.0, 0.5, 1.0)
        self.assertAlmostEqual(ekf.x, 0.0, places=6)
        self.assertAlmostEqual(ekf.y, 0.0, places=6)
        self.assertAlmostEqual(ekf.yaw, 0.5, places=6)

    def test_yaw_update_converges(self):
        ekf = Pose2DEKF(yaw=0.0)
        for _ in range(50):
            ekf.update_yaw(1.0, 1e-3)
        self.assertGreater(ekf.yaw, 0.9)  # converged toward 1.0 rad
        self.assertLessEqual(ekf.yaw, 1.0)

    def test_position_update_pulls_state(self):
        ekf = Pose2DEKF()
        ekf.update_position(2.0, 3.0, 1.0)
        self.assertGreater(ekf.x, 0.0)
        self.assertGreater(ekf.y, 0.0)
        self.assertLess(ekf.x, 2.0)  # partial correction, not a jump

    def test_covariance_shrinks_after_update(self):
        ekf = Pose2DEKF()
        before = ekf.yaw_var
        ekf.update_yaw(0.5, 1e-3)
        self.assertLess(ekf.yaw_var, before)

    def test_reset_restores_defaults(self):
        ekf = Pose2DEKF()
        ekf.predict(1.0, 1.0, 1.0, 1.0)
        ekf.reset(x=5.0, y=-2.0, yaw=0.3)
        self.assertEqual((ekf.x, ekf.y), (5.0, -2.0))
        self.assertAlmostEqual(ekf.yaw, 0.3)
        self.assertAlmostEqual(ekf.pos_var, 1e-4)


class TestNmeaParsing(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # gps_node imports only stdlib + rclpy; rclpy may be absent on hosts.
        try:
            from thunders_sensors.gps_node import nmea_to_degrees, parse_gga
        except ImportError:
            raise unittest.SkipTest("rclpy not available on the host")
        cls.nmea_to_degrees = nmea_to_degrees
        cls.parse_gga = parse_gga

    def test_nmea_coordinate_conversion(self):
        # 07551.2345 -> 7 deg 51.2345 min = 7.85391 deg
        self.assertAlmostEqual(self.nmea_to_degrees(7551.2345), 7.8539, places=4)
        self.assertAlmostEqual(self.nmea_to_degrees(631.0), 10.516667, places=5)

    def test_parse_gga_with_fix(self):
        sentence = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47"
        fields = sentence.split(",")
        fix = self.parse_gga(fields)
        self.assertEqual(fix["fix_quality"], 1)
        self.assertEqual(fix["satellites"], 8)
        self.assertAlmostEqual(fix["latitude"], 48.1173, places=4)
        self.assertAlmostEqual(fix["longitude"], 11.516667, places=4)
        self.assertAlmostEqual(fix["altitude"], 545.4)

    def test_parse_gga_no_fix(self):
        sentence = "$GPGGA,123519,,,,,0,00,,,M,,M,,*66"
        fix = self.parse_gga(sentence.split(","))
        self.assertEqual(fix["fix_quality"], 0)
        self.assertIsNone(fix["latitude"])
        self.assertIsNone(fix["longitude"])


if __name__ == "__main__":
    unittest.main()
