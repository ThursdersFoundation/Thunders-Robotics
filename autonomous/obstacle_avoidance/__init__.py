"""Obstacle avoidance package - detection, tracking and safe steering."""
from .obstacle_config import ObstacleConfig, DynamicWindowConfig
from .obstacle_detector import ObstacleDetector, Detection
from .obstacle_tracker import ObstacleTracker, TrackedObstacle
from .obstacle_classifier import (ObstacleClassifier, ObstacleClassification,
                                  MotionKind, SizeClass)
from .collision_checker import CollisionChecker, Footprint
from .collision_prediction import (CollisionPrediction, CollisionRisk,
                                   time_to_collision)
from .dynamic_window_approach import DynamicWindowApproach, DWAResult
from .potential_field import PotentialField, PotentialFieldConfig
from .velocity_obstacle import VelocityObstacle, VOResult
from .emergency_stop import EmergencyStop, EmergencyStopState
from .avoidance_controller import AvoidanceController

__all__ = [
    "ObstacleConfig", "DynamicWindowConfig",
    "ObstacleDetector", "Detection",
    "ObstacleTracker", "TrackedObstacle",
    "ObstacleClassifier", "ObstacleClassification",
    "MotionKind", "SizeClass",
    "CollisionChecker", "Footprint",
    "CollisionPrediction", "CollisionRisk", "time_to_collision",
    "DynamicWindowApproach", "DWAResult",
    "PotentialField", "PotentialFieldConfig",
    "VelocityObstacle", "VOResult",
    "EmergencyStop", "EmergencyStopState",
    "AvoidanceController",
]
