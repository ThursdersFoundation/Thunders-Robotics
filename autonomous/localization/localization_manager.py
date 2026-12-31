"""Localization manager - the façade of the localization subsystem.

Wires together odometry integration, an estimation backend (EKF,
particle filter or plain dead reckoning) and external corrections
(position fixes, landmarks).  Higher layers (navigation, SLAM) only ever
talk to this class.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

from .pose_estimator import Pose, Twist
from .odometry import WheelOdometry
from .dead_reckoning import DeadReckoning
from .extended_kalman_filter import UnicycleEKF
from .particle_filter import ParticleFilter
from .localization_config import LocalizationConfig


class LocalizationManager:
    """Single entry point for robot pose estimation.

    Typical cycle::

        loc = LocalizationManager(LocalizationConfig())
        loc.reset(Pose(0, 0, 0))
        loc.update_odometry(v, w, dt)            # every cycle
        loc.update_position_fix(gps_x, gps_y)    # when available
        pose = loc.get_pose()
    """

    def __init__(self, config: Optional[LocalizationConfig] = None):
        self.config = config if config is not None else LocalizationConfig()
        self._odometry = WheelOdometry(track_width=self.config.track_width)
        self._twist = Twist()
        self._last_update_time: Optional[float] = None
        self._build_backend()

    # ------------------------------------------------------------------ #
    def _build_backend(self) -> None:
        backend = self.config.estimator.lower()
        initial = Pose(self.config.initial_x, self.config.initial_y,
                       self.config.initial_theta)
        if backend == "ekf":
            self._backend = UnicycleEKF(
                initial_xy=(initial.x, initial.y),
                initial_theta=initial.theta,
                initial_covariance=self.config.initial_covariance,
                sigma_v=self.config.sigma_v, sigma_w=self.config.sigma_w)
            self._backend_kind = "ekf"
        elif backend in ("particle", "mcl"):
            self._backend = ParticleFilter(
                num_particles=self.config.num_particles,
                motion_noise=(self.config.sigma_v, self.config.sigma_w,
                              self.config.sigma_theta),
                seed=self.config.seed)
            self._backend.initialize_around(
                initial, xy_std=self.config.initial_covariance,
                theta_std=self.config.initial_covariance)
            self._backend_kind = "particle"
        elif backend in ("dead_reckoning", "dead-reckoning", "odom"):
            self._backend = DeadReckoning(initial, self.config.sigma_v,
                                          self.config.sigma_w)
            self._backend_kind = "dead_reckoning"
        else:
            raise ValueError(f"unknown estimator backend: {backend!r}")

    def reset(self, pose: Optional[Pose] = None) -> None:
        """Hard reset of every estimator to ``pose``."""
        pose = pose if pose is not None else Pose(
            self.config.initial_x, self.config.initial_y,
            self.config.initial_theta)
        self._odometry.reset(pose)
        self._twist = Twist()
        if self._backend_kind == "ekf":
            self._backend = UnicycleEKF((pose.x, pose.y), pose.theta,
                                        self.config.initial_covariance,
                                        self.config.sigma_v,
                                        self.config.sigma_w)
        elif self._backend_kind == "particle":
            self._backend.initialize_around(pose)
        else:
            self._backend.reset(pose)

    # ------------------------------------------------------------------ #
    # Inputs
    # ------------------------------------------------------------------ #
    def update_odometry(self, v: float, w: float, dt: float) -> Pose:
        """Propagate with body velocities (must be called every cycle)."""
        if dt <= 0.0:
            return self.get_pose()
        self._twist = Twist(v, w)
        self._odometry.update_twist(self._twist, dt)
        if self._backend_kind == "ekf":
            self._backend.predict_odometry(v, w, dt)
        elif self._backend_kind == "particle":
            self._backend.predict(v, w, dt)
        else:
            self._backend.update(self._twist, dt)
        return self.get_pose()

    def update_position_fix(self, x: float, y: float,
                            sigma: Optional[float] = None) -> Pose:
        """Absolute position correction (GPS / motion capture / SLAM)."""
        sigma = sigma if sigma is not None else self.config.position_fix_sigma
        if self._backend_kind == "ekf":
            self._backend.update_position(x, y, sigma)
        elif self._backend_kind == "particle":
            self._backend.update_with_position(x, y, sigma)
        else:
            # Dead reckoning has no correction mechanism; snap to the fix.
            self._backend.reset(Pose(x, y, self._backend.get_pose().theta))
        return self.get_pose()

    def update_landmark(self, measured_range: float, measured_bearing: float,
                        landmark_xy: Tuple[float, float]) -> Pose:
        """Range/bearing correction to a known landmark position."""
        if self._backend_kind == "ekf":
            self._backend.update_landmark(
                measured_range, measured_bearing, landmark_xy,
                sigma_range=self.config.range_sigma,
                sigma_bearing=self.config.bearing_sigma)
        elif self._backend_kind == "particle":
            self._backend.update_with_landmarks(
                [(measured_range, measured_bearing, landmark_xy)],
                sigma_range=self.config.range_sigma,
                sigma_bearing=self.config.bearing_sigma)
        return self.get_pose()

    # ------------------------------------------------------------------ #
    # Outputs
    # ------------------------------------------------------------------ #
    def get_pose(self) -> Pose:
        if self._backend_kind == "ekf":
            return self._backend.pose()
        if self._backend_kind == "particle":
            return self._backend.estimate_pose(resample=True)
        return self._backend.get_pose()

    def get_twist(self) -> Twist:
        """Latest body velocity (from the odometry input)."""
        return Twist(self._twist.linear, self._twist.angular)

    def get_odometry_pose(self) -> Pose:
        """Raw (uncorrected) wheel-odometry pose - useful for TF odom."""
        return self._odometry.get_pose()

    def get_uncertainty(self) -> float:
        """1-sigma position uncertainty of the active backend."""
        if self._backend_kind == "ekf":
            return self._backend.position_uncertainty
        if self._backend_kind == "particle":
            sx, sy = self._backend.spread()
            return math.hypot(sx, sy)
        return self._backend.estimated_drift()

    @property
    def backend(self) -> str:
        return self._backend_kind
