"""Linear Kalman filter and a constant-velocity position preset.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from typing import Optional, Sequence

import numpy as np


class KalmanFilter:
    """Discrete-time linear Kalman filter.

    Model:  x[k] = F x[k-1] + B u[k-1] + w,   w ~ N(0, Q)
            z[k] = H x[k] + v,                v ~ N(0, R)
    """

    def __init__(self, state: np.ndarray, covariance: np.ndarray):
        self.x = np.asarray(state, dtype=float).reshape(-1, 1)
        self.P = np.asarray(covariance, dtype=float)
        if self.P.shape[0] != self.P.shape[1]:
            raise ValueError("covariance must be square")
        if self.P.shape[0] != self.x.shape[0]:
            raise ValueError("state and covariance dimensions must match")

    # ------------------------------------------------------------------ #
    def predict(self, F: np.ndarray, Q: np.ndarray,
                B: Optional[np.ndarray] = None,
                u: Optional[np.ndarray] = None) -> np.ndarray:
        """Propagation step."""
        F = np.asarray(F, dtype=float)
        Q = np.asarray(Q, dtype=float)
        if B is not None and u is not None:
            u = np.asarray(u, dtype=float).reshape(-1, 1)
            self.x = F @ self.x + np.asarray(B, dtype=float) @ u
        else:
            self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)  # keep symmetric
        return self.x.flatten().copy()

    def update(self, z: np.ndarray, H: np.ndarray, R: np.ndarray) -> np.ndarray:
        """Correction step with measurement ``z``."""
        z = np.asarray(z, dtype=float).reshape(-1, 1)
        H = np.asarray(H, dtype=float)
        R = np.asarray(R, dtype=float)

        innovation = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innovation
        I_KH = np.eye(self.x.shape[0]) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T  # Joseph form
        self.P = 0.5 * (self.P + self.P.T)
        return self.x.flatten().copy()

    # ------------------------------------------------------------------ #
    @property
    def state(self) -> np.ndarray:
        return self.x.flatten()

    @property
    def covariance(self) -> np.ndarray:
        return self.P.copy()


class ConstantVelocityKF(KalmanFilter):
    """4-state [x, y, vx, vy] filter with position measurements.

    Process noise is derived from a piecewise-constant white
    acceleration model; measurements are noisy (x, y) positions.
    """

    def __init__(self, initial_xy: Sequence[float] = (0.0, 0.0),
                 initial_covariance: float = 1.0,
                 sigma_accel: float = 0.5, sigma_meas: float = 0.1):
        state = np.array([initial_xy[0], initial_xy[1], 0.0, 0.0])
        P = np.eye(4) * initial_covariance
        super().__init__(state, P)
        self.sigma_accel = sigma_accel
        self.sigma_meas = sigma_meas

    @staticmethod
    def _F(dt: float) -> np.ndarray:
        return np.array([
            [1.0, 0.0, dt, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])

    def _Q(self, dt: float) -> np.ndarray:
        sa = self.sigma_accel
        return (sa ** 2) * np.array([
            [dt ** 4 / 4.0, 0.0, dt ** 3 / 2.0, 0.0],
            [0.0, dt ** 4 / 4.0, 0.0, dt ** 3 / 2.0],
            [dt ** 3 / 2.0, 0.0, dt ** 2, 0.0],
            [0.0, dt ** 3 / 2.0, 0.0, dt ** 2],
        ])

    def predict(self, dt: float, *args, **kwargs) -> np.ndarray:  # type: ignore[override]
        return super().predict(self._F(dt), self._Q(dt))

    def update_position(self, x: float, y: float,
                        sigma: Optional[float] = None) -> np.ndarray:
        H = np.array([[1.0, 0.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0, 0.0]])
        s = sigma if sigma is not None else self.sigma_meas
        R = (s ** 2) * np.eye(2)
        return super().update(np.array([x, y]), H, R)

    def position(self) -> np.ndarray:
        return self.x.flatten()[:2]

    def velocity(self) -> np.ndarray:
        return self.x.flatten()[2:]
