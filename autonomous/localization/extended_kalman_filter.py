"""Extended Kalman filter (generic core + unicycle-robot preset).

The :class:`UnicycleEKF` tracks [x, y, theta] with odometry controls
(v, omega) in the predict step and supports GPS-like position fixes and
range/bearing landmark observations in the update step.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

import numpy as np

from .coordinate_transform import normalize_angle


class ExtendedKalmanFilter:
    """Generic discrete-time EKF.

    Subclasses (or callers) supply the nonlinear motion model ``f`` and
    measurement model ``h`` together with their Jacobians.
    """

    def __init__(self, state: Sequence[float], covariance: np.ndarray):
        self.x = np.asarray(state, dtype=float).reshape(-1, 1)
        self.P = np.asarray(covariance, dtype=float)
        if self.P.shape != (self.x.shape[0], self.x.shape[0]):
            raise ValueError("state/covariance shape mismatch")

    def predict(self, f, F_jacobian, Q: np.ndarray, *control_args):
        """``f(x, *control_args) -> x_next`` and its Jacobian."""
        F = np.asarray(F_jacobian(self.x, *control_args), dtype=float)
        self.x = np.asarray(f(self.x, *control_args), dtype=float).reshape(-1, 1)
        self.P = F @ self.P @ F.T + np.asarray(Q, dtype=float)
        self.P = 0.5 * (self.P + self.P.T)
        return self.x.flatten().copy()

    def update(self, z, h, H_jacobian, R: np.ndarray):
        """``h(x) -> z_hat`` and its Jacobian evaluated at the current state."""
        z = np.asarray(z, dtype=float).reshape(-1, 1)
        H = np.asarray(H_jacobian(self.x), dtype=float)
        R = np.asarray(R, dtype=float)

        z_hat = np.asarray(h(self.x), dtype=float).reshape(-1, 1)
        innovation = z - z_hat
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innovation
        I_KH = np.eye(self.x.shape[0]) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T  # Joseph form
        self.P = 0.5 * (self.P + self.P.T)
        return self.x.flatten().copy()

    @property
    def state(self) -> np.ndarray:
        return self.x.flatten()


class UnicycleEKF(ExtendedKalmanFilter):
    """3-state EKF [x, y, theta] for a differential-drive robot.

    Predict uses odometry (v, omega, dt); updates accept absolute
    position fixes and range/bearing landmarks.
    """

    EPS_OMEGA = 1e-6

    def __init__(self, initial_xy: Sequence[float] = (0.0, 0.0),
                 initial_theta: float = 0.0,
                 initial_covariance: float = 0.1,
                 sigma_v: float = 0.05, sigma_w: float = 0.05):
        super().__init__([initial_xy[0], initial_xy[1], initial_theta],
                         np.eye(3) * initial_covariance)
        self.sigma_v = sigma_v
        self.sigma_w = sigma_w

    # ------------------------------------------------------------------ #
    # Motion model
    # ------------------------------------------------------------------ #
    def _f(self, x, v, w, dt):
        px, py, th = x.flatten()
        if abs(w) < self.EPS_OMEGA:
            return np.array([px + v * dt * math.cos(th),
                             py + v * dt * math.sin(th),
                             th])
        return np.array([
            px + (v / w) * (math.sin(th + w * dt) - math.sin(th)),
            py - (v / w) * (math.cos(th + w * dt) - math.cos(th)),
            th + w * dt,
        ])

    def _F(self, x, v, w, dt):
        th = float(x[2])
        if abs(w) < self.EPS_OMEGA:
            return np.array([
                [1.0, 0.0, -v * dt * math.sin(th)],
                [0.0, 1.0,  v * dt * math.cos(th)],
                [0.0, 0.0, 1.0],
            ])
        ratio = v / w
        dtheta = w * dt
        return np.array([
            [1.0, 0.0, ratio * (math.cos(th + dtheta) - math.cos(th))],
            [0.0, 1.0, ratio * (math.sin(th + dtheta) - math.sin(th))],
            [0.0, 0.0, 1.0],
        ])

    def _Q(self, v, w, dt):
        """Motion noise; heading noise couples into position uncertainty."""
        sv, sw = self.sigma_v, self.sigma_w
        var_v = (sv * abs(v) * dt) ** 2
        var_w = (sw * abs(w) * dt) ** 2 + (sw * abs(v) * dt) ** 2
        return np.diag([var_v, var_v, var_w])

    def predict_odometry(self, v: float, w: float, dt: float) -> np.ndarray:
        return self.predict(self._f, self._F, self._Q(v, w, dt), v, w, dt)

    # ------------------------------------------------------------------ #
    # Measurement models
    # ------------------------------------------------------------------ #
    def update_position(self, x_meas: float, y_meas: float,
                        sigma: float = 0.2) -> np.ndarray:
        H = np.array([[1.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0]])
        R = (sigma ** 2) * np.eye(2)
        return self.update((x_meas, y_meas),
                           lambda s: s[:2],
                           lambda s: H,
                           R)

    def update_landmark(self, measured_range: float, measured_bearing: float,
                        landmark_xy: Tuple[float, float],
                        sigma_range: float = 0.1,
                        sigma_bearing: float = 0.05) -> np.ndarray:
        """Range/bearing update to a landmark with known world position."""

        def h(state):
            px, py, th = state.flatten()
            dx = landmark_xy[0] - px
            dy = landmark_xy[1] - py
            return np.array([math.hypot(dx, dy),
                             normalize_angle(math.atan2(dy, dx) - th)])

        def H_jacobian(state):
            px, py, _ = state.flatten()
            dx = landmark_xy[0] - px
            dy = landmark_xy[1] - py
            rng = max(math.hypot(dx, dy), 1e-6)
            return np.array([
                [-dx / rng, -dy / rng, 0.0],
                [dy / rng ** 2, -dx / rng ** 2, -1.0],
            ])

        R = np.diag([sigma_range ** 2, sigma_bearing ** 2])

        # Wrap the bearing innovation to [-pi, pi].
        px, py, th = self.x.flatten()
        dx = landmark_xy[0] - px
        dy = landmark_xy[1] - py
        pred_bearing = math.atan2(dy, dx) - th
        innovation_bearing = normalize_angle(measured_bearing - pred_bearing)
        z_corrected = pred_bearing + innovation_bearing
        return self.update((measured_range, z_corrected), h, H_jacobian, R)

    # ------------------------------------------------------------------ #
    def pose(self):
        from .pose_estimator import Pose
        px, py, th = self.state
        return Pose(px, py, normalize_angle(th))

    @property
    def position_uncertainty(self) -> float:
        """1-sigma radius of the positional uncertainty ellipse."""
        return float(math.sqrt(self.P[0, 0] + self.P[1, 1]))
