"""IMU processing: bias calibration, complementary attitude, heading rate."""
from __future__ import annotations

import numpy as np

from robotics.common.math.geometry import wrap_angle


class GyroCalibrator:
    """Estimates the gyro bias from stationary samples."""

    def __init__(self):
        self._samples = []

    def add_stationary_sample(self, gyro):
        gyro = np.asarray(gyro, dtype=float).ravel()
        if gyro.size != 3:
            raise ValueError("gyro sample must be a 3-vector")
        self._samples.append(gyro)

    @property
    def bias(self):
        if not self._samples:
            return np.zeros(3)
        return np.mean(np.asarray(self._samples), axis=0)

    @property
    def n_samples(self):
        return len(self._samples)

    def correct(self, gyro):
        return np.asarray(gyro, dtype=float).ravel() - self.bias


class ComplementaryFilter:
    """Roll/pitch from accel + gyro via complementary blending.

    ``roll = a (roll + gx dt) + (1 - a) roll_acc`` and similarly for pitch,
    with ``roll_acc = atan2(ay, az)`` and
    ``pitch_acc = atan2(-ax, hypot(ay, az))``.
    """

    def __init__(self, alpha=0.98):
        if not 0.0 <= alpha <= 1.0:
            raise ValueError("alpha must be within [0, 1]")
        self.alpha = float(alpha)
        self.roll = 0.0
        self.pitch = 0.0

    def update(self, accel, gyro, dt):
        accel = np.asarray(accel, dtype=float).ravel()
        gyro = np.asarray(gyro, dtype=float).ravel()
        ax, ay, az = accel
        gx, gy, _ = gyro
        roll_acc = float(np.arctan2(ay, az))
        pitch_acc = float(np.arctan2(-ax, np.hypot(ay, az)))
        self.roll = self.alpha * (self.roll + gx * dt) + (1 - self.alpha) * roll_acc
        self.pitch = self.alpha * (self.pitch + gy * dt) + (1 - self.alpha) * pitch_acc
        return self.roll, self.pitch

    def reset(self):
        self.roll = 0.0
        self.pitch = 0.0


def integrate_heading(heading, gyro_z, dt):
    """Yaw integration from the (bias-corrected) z gyro."""
    return wrap_angle(float(heading) + float(gyro_z) * dt)
