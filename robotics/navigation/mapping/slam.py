"""EKF-SLAM: simultaneous localization and mapping with range-bearing landmarks."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle


class EKFSLAM:
    """Online EKF-SLAM with Mahalanobis data association.

    State: ``[x, y, theta, mx_1, my_1, mx_2, my_2, ...]``. Measurements are
    ``(range, bearing)`` pairs; unknown landmarks are initialised from the
    current pose estimate.
    """

    def __init__(self, initial_pose=(0.0, 0.0, 0.0),
                 motion_std=(0.05, 0.05, 0.02), range_std=0.1,
                 bearing_std=0.05, association_threshold=9.21):
        self.x = np.asarray(initial_pose, dtype=float).copy()
        self.P = np.zeros((3, 3))
        self.P[:3, :3] = np.diag([0.01, 0.01, 0.005])
        self.motion_std = np.asarray(motion_std, dtype=float)
        self.R = np.diag([range_std ** 2, bearing_std ** 2])
        self.threshold = float(association_threshold)
        self.n_landmarks = 0

    @property
    def pose(self):
        return self.x[:3].copy()

    def predict(self, v, omega, dt):
        """Unicycle motion update (landmark states unchanged)."""
        theta = self.x[2]
        n = self.x.size
        self.x[0] += v * dt * np.cos(theta)
        self.x[1] += v * dt * np.sin(theta)
        self.x[2] = wrap_angle(theta + omega * dt)
        F = np.eye(n)
        F[0, 2] = -v * dt * np.sin(theta)
        F[1, 2] = v * dt * np.cos(theta)
        Q = np.diag((self.motion_std * dt) ** 2)
        full_Q = np.zeros((n, n))
        full_Q[:3, :3] = Q
        self.P = F @ self.P @ F.T + full_Q

    def _measurement_model(self, landmark_index):
        """(h, H) for the (range, bearing) of one landmark."""
        i = 3 + 2 * landmark_index
        dx = self.x[i] - self.x[0]
        dy = self.x[i + 1] - self.x[1]
        q = dx * dx + dy * dy
        r = np.sqrt(max(q, 1e-12))
        bearing = wrap_angle(np.arctan2(dy, dx) - self.x[2])
        n = self.x.size
        H = np.zeros((2, n))
        H[0, 0] = -dx / r
        H[0, 1] = -dy / r
        H[0, i] = dx / r
        H[0, i + 1] = dy / r
        H[1, 0] = dy / q
        H[1, 1] = -dx / q
        H[1, 2] = -1.0
        H[1, i] = -dy / q
        H[1, i + 1] = dx / q
        return np.array([r, bearing]), H

    def _associate(self, measurement):
        """Mahalanobis association; returns the landmark index or None."""
        z = np.asarray(measurement, dtype=float)
        best_idx, best_d2 = None, self.threshold
        for i in range(self.n_landmarks):
            h, H = self._measurement_model(i)
            innovation = z - h
            innovation[1] = wrap_angle(innovation[1])
            S = H @ self.P @ H.T + self.R
            try:
                d2 = float(innovation @ np.linalg.solve(S, innovation))
            except np.linalg.LinAlgError:
                continue
            if d2 < best_d2:
                best_idx, best_d2 = i, d2
        return best_idx

    def _init_landmark(self, measurement):
        """Add a new landmark from (range, bearing) at the current pose."""
        r, phi = float(measurement[0]), float(measurement[1])
        theta = self.x[2]
        angle = theta + phi
        mx = self.x[0] + r * np.cos(angle)
        my = self.x[1] + r * np.sin(angle)
        self.x = np.concatenate([self.x, [mx, my]])
        n_old = self.P.shape[0]
        J = np.zeros((2, 3))
        J[0, 0] = 1.0
        J[1, 1] = 1.0
        J[0, 2] = -r * np.sin(angle)
        J[1, 2] = r * np.cos(angle)
        P_xx = self.P[:3, :3]
        P_xl = P_xx @ J.T                       # 3 x 2
        P_ll = J @ P_xx @ J.T + self.R          # 2 x 2
        new_P = np.zeros((n_old + 2, n_old + 2))
        new_P[:n_old, :n_old] = self.P
        new_P[:3, n_old:] = P_xl
        new_P[n_old:, :3] = P_xl.T
        new_P[n_old:, n_old:] = P_ll
        self.P = new_P
        self.n_landmarks += 1

    def update(self, measurements):
        """Process a list of (range, bearing) measurements."""
        results = []
        for measurement in measurements:
            idx = self._associate(measurement)
            if idx is None:
                self._init_landmark(measurement)
                results.append(("new", self.n_landmarks - 1))
                continue
            h, H = self._measurement_model(idx)
            innovation = np.asarray(measurement, dtype=float) - h
            innovation[1] = wrap_angle(innovation[1])
            S = H @ self.P @ H.T + self.R
            K = self.P @ H.T @ np.linalg.inv(S)
            self.x = self.x + K @ innovation
            self.x[2] = wrap_angle(self.x[2])
            I_KH = np.eye(self.x.size) - K @ H
            self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
            results.append(("matched", idx))
        return results

    def landmarks(self):
        """Estimated landmark positions as an (n, 2) array."""
        if self.n_landmarks == 0:
            return np.zeros((0, 2))
        coords = self.x[3:].reshape(self.n_landmarks, 2)
        return coords.copy()
