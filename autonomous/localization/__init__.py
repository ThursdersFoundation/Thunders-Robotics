"""Localization package - pose estimation for the Thunders Robotics stack."""
from .pose_estimator import Point2D, Pose, Twist, PoseEstimator
from .coordinate_transform import (normalize_angle, angle_difference,
                                   rotation_matrix_2d, se2_matrix,
                                   pose_from_se2, transform_point,
                                   inverse_transform_point, inverse_pose,
                                   compose_poses, yaw_from_quaternion,
                                   quaternion_from_yaw)
from .odometry import WheelOdometry
from .dead_reckoning import DeadReckoning
from .kalman_filter import KalmanFilter, ConstantVelocityKF
from .extended_kalman_filter import ExtendedKalmanFilter, UnicycleEKF
from .particle_filter import ParticleFilter
from .sensor_fusion import fuse_gaussians, SensorFusion, ComplementaryFilter
from .localization_config import LocalizationConfig
from .localization_manager import LocalizationManager

__all__ = [
    "Point2D", "Pose", "Twist", "PoseEstimator",
    "normalize_angle", "angle_difference", "rotation_matrix_2d",
    "se2_matrix", "pose_from_se2", "transform_point",
    "inverse_transform_point", "inverse_pose", "compose_poses",
    "yaw_from_quaternion", "quaternion_from_yaw",
    "WheelOdometry", "DeadReckoning",
    "KalmanFilter", "ConstantVelocityKF",
    "ExtendedKalmanFilter", "UnicycleEKF",
    "ParticleFilter",
    "fuse_gaussians", "SensorFusion", "ComplementaryFilter",
    "LocalizationConfig", "LocalizationManager",
]
