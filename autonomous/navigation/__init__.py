"""Navigation package - mission-level autonomy orchestration."""
from .navigation_state import (NavigationState, NavigationStateMachine,
                               InvalidTransition)
from .navigation_config import NavigationConfig, ControllerConfig
from .navigation_utils import (normalize_angle, angle_difference,
                               path_length, closest_point_on_path,
                               lookahead_point, distance_to_point,
                               reached_position, reached_pose, path_bounds)
from .navigation_controller import ControlCommand, PurePursuitController
from .waypoint_manager import Waypoint, WaypointEvent, WaypointManager
from .waypoint_follower import WaypointFollower
from .route_manager import Route, RouteManager
from .navigation_manager import NavigationManager

__all__ = [
    "NavigationState", "NavigationStateMachine", "InvalidTransition",
    "NavigationConfig", "ControllerConfig",
    "normalize_angle", "angle_difference", "path_length",
    "closest_point_on_path", "lookahead_point", "distance_to_point",
    "reached_position", "reached_pose", "path_bounds",
    "ControlCommand", "PurePursuitController",
    "Waypoint", "WaypointEvent", "WaypointManager", "WaypointFollower",
    "Route", "RouteManager", "NavigationManager",
]
