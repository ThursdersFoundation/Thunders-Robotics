"""Multi-sensor fusion: complementary heading, 1-D Kalman, pose fusion."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle


class HeadingComplementary:
    """Fuses odometry heading with gyro rate: blend of integration and fix."""

    def __init__(self, alpha=0.98, initial_heading=0.0):
        self.alpha = float(alpha)
        self.heading = float(initial_heading)

    def update(self, odom_heading, gyro_rate, dt):
        """One fusion step; returns the fused heading."""
        integrated = wrap_angle(self.heading + float(gyro_rate) * dt)
        self.heading = self.alpha * integrated + (1 - self.alpha) * wrap_angle(
            float(odom_heading))
        return wrap_angle(self.heading)


class PositionKalman1D:
    """Scalar Kalman filter for one position axis (e.g. fused GPS + odom)."""

    def __init__(self, initial_state=0.0, initial_variance=1.0,
                 process_variance=0.01):
        self.x = float(initial_state)
        self.P = float(initial_variance)
        self.q = float(process_variance)

    def predict(self, velocity=0.0, dt=1.0):
        """Constant-velocity prediction."""
        self.x += float(velocity) * dt
        self.P += self.q * dt
        return self.x

    def update(self, measurement, measurement_variance):
        """Standard scalar measurement update; returns the innovation."""
        measurement = float(measurement)
        innovation = measurement - self.x
        K = self.P / (self.P + float(measurement_variance))
        self.x += K * innovation
        self.P = (1.0 - K) * self.P
        return float(innovation)


class SensorFusion:
    """Pose (x, y, theta) fusion of wheel odometry + gyro + GPS.

    Prediction is the unicycle model; updates are available for absolute
    position (GPS / landmarks) and absolute heading (IMU / compass).
    """

    def __init__(self, initial_pose=(0.0, 0.0, 0.0),
                 process_std=(0.03, 0.03, 0.06)):
        self.pose = np.asarray(initial_pose, dtype=float).copy()
        self.P = np.diag([0.05, 0.05, 0.02])
        self.process_std = np.asarray(process_std, dtype=float)

    def predict(self, v, omega, dt):
        """Unicycle prediction with covariance propagation."""
        theta = self.pose[2]
        F = np.eye(3)
        F[0, 2] = -v * dt * np.sin(theta)
        F[1, 2] = v * dt * np.cos(theta)
        self.pose[0] += v * dt * np.cos(theta)
        self.pose[1] += v * dt * np.sin(theta)
        self.pose[2] = wrap_angle(theta + omega * dt)
        Q = np.diag((self.process_std * dt) ** 2)
        self.P = F @ self.P @ F.T + Q
        return self.pose.copy()

    def update_position(self, x_meas, y_meas, std=0.2):
        """GPS-style absolute position update."""
        H = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        z = np.array([float(x_meas), float(y_meas)])
        innovation = z - self.pose[:2]
        S = H @ self.P @ H.T + std ** 2 * np.eye(2)
        K = self.P @ H.T @ np.linalg.inv(S)
        self.pose = self.pose + K @ innovation
        self.pose[2] = wrap_angle(self.pose[2])
        I_KH = np.eye(3) - K @ H
        self.P = I_KH @ self.P @ I_KH.T
        return self.pose.copy()

    def update_heading(self, theta_meas, std=0.05):
        """Absolute heading update (innovation angle-wrapped)."""
        H = np.array([[0.0, 0.0, 1.0]])
        innovation = wrap_angle(float(theta_meas) - self.pose[2])
        S = float((H @ self.P @ H.T)[0, 0]) + std ** 2
        K = (self.P @ H.T).ravel() / S
        self.pose = self.pose + K * innovation
        self.pose[2] = wrap_angle(self.pose[2])
        I_KH = np.eye(3) - np.outer(K, H)
        self.P = I_KH @ self.P @ I_KH.T
        return self.pose.copy()
