"""Generic EKF plus a ready-made (x, y, theta) pose localizer."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle


class ExtendedKalmanFilter:
    """Discrete EKF with explicit Jacobians supplied per step."""

    def __init__(self, x, P):
        self.x = np.asarray(x, dtype=float).ravel().copy()
        self.P = np.asarray(P, dtype=float).copy()

    def predict(self, f, F, Q):
        """x = f(x); P = F P F^T + Q."""
        self.x = np.asarray(f(self.x), dtype=float).ravel()
        self.P = np.asarray(F, dtype=float) @ self.P @ np.asarray(F, dtype=float).T \
            + np.asarray(Q, dtype=float)
        return self.x.copy()

    def update(self, z, h, H, R):
        """Standard innovation update; returns the innovation norm."""
        z = np.asarray(z, dtype=float).ravel()
        H = np.asarray(H, dtype=float)
        R = np.asarray(R, dtype=float)
        innovation = z - np.asarray(h(self.x), dtype=float).ravel()
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innovation
        I_KH = np.eye(self.x.size) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T   # Joseph form
        return float(np.linalg.norm(innovation))


class PoseEKF:
    """Unicycle pose EKF fusing wheel odometry, GPS and heading fixes."""

    def __init__(self, initial_pose=(0.0, 0.0, 0.0),
                 process_std=(0.02, 0.02, 0.05)):
        x = np.asarray(initial_pose, dtype=float)
        self.ekf = ExtendedKalmanFilter(x, 0.1 * np.eye(3))
        self.process_std = np.asarray(process_std, dtype=float)

    @property
    def pose(self):
        return self.ekf.x.copy()

    @property
    def covariance(self):
        return self.ekf.P.copy()

    def predict(self, v, omega, dt):
        """Motion update from the body twist (unicycle model)."""
        theta = self.ekf.x[2]

        def f(state):
            out = state.copy()
            out[0] += v * dt * np.cos(state[2])
            out[1] += v * dt * np.sin(state[2])
            out[2] = wrap_angle(state[2] + omega * dt)
            return out

        F = np.eye(3)
        F[0, 2] = -v * dt * np.sin(theta)
        F[1, 2] = v * dt * np.cos(theta)
        Q = np.diag((self.process_std * dt) ** 2)
        return self.ekf.predict(f, F, Q)

    def update_position(self, x_meas, y_meas, std=0.1):
        """Absolute position fix (GPS / marker)."""
        H = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        return self.ekf.update([x_meas, y_meas],
                               lambda s: s[:2], H, std ** 2 * np.eye(2))

    def update_heading(self, theta_meas, std=0.05):
        """Absolute heading fix (IMU / compass); innovation is angle-wrapped."""
        H = np.array([[0.0, 0.0, 1.0]])

        def h(state):
            return [wrap_angle(state[2])]

        innovation = self.ekf.update([wrap_angle(theta_meas)], h, H,
                                     np.array([[std ** 2]]))
        return innovation
