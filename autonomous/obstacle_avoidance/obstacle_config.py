"""Configuration for the obstacle avoidance subsystem.

Defaults mirror ``autonomous/config/obstacle_avoidance.yaml``.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict


@dataclass
class ObstacleConfig:
    # --- Detection --------------------------------------------------- #
    cluster_distance_threshold: float = 0.15  # m between scan points (base)
    cluster_range_factor: float = 3.0  # scales with range*beam spacing
    min_cluster_size: int = 2                  # points to accept a cluster
    max_detection_range: float = 8.0           # m

    # --- Tracking ---------------------------------------------------- #
    gating_distance: float = 0.5      # max association distance (m)
    max_missed_updates: int = 5       # frames before a track is dropped
    track_process_sigma: float = 0.3  # KF process noise (accel m/s^2)
    track_measurement_sigma: float = 0.05

    # --- Classification ---------------------------------------------- #
    dynamic_speed_threshold: float = 0.25   # m/s => obstacle is "dynamic"
    static_confirm_updates: int = 3         # frames below threshold => static

    # --- Avoidance ---------------------------------------------------- #
    preferred_method: str = "dwa"   # "dwa" | "potential_field" | "velocity_obstacle"
    command_smoothing: float = 0.6  # low-pass factor on output commands
    robot_radius: float = 0.20      # circumscribed footprint radius (m)

    # --- Emergency stop ------------------------------------------------ #
    emergency_deceleration: float = 2.5   # m/s^2 braking capability
    emergency_margin: float = 0.30        # extra stopping distance margin (m)
    emergency_corridor_width: float = 0.05  # extra corridor half-width
                                           # beyond the robot radius (m)
    emergency_release_factor: float = 1.5   # must be clear by this much

    # ------------------------------------------------------------------ #
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "ObstacleConfig":
        valid = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in data.items() if k in valid})

    @classmethod
    def from_yaml(cls, path: str) -> "ObstacleConfig":
        from ..localization.localization_config import load_yaml_dict
        return cls.from_dict(load_yaml_dict(path))

    def to_dynamic_window_config(self) -> "DynamicWindowConfig":
        """Project the shared fields into a DWA/VO parameter set."""
        return DynamicWindowConfig(robot_radius=self.robot_radius)


@dataclass
class DynamicWindowConfig:
    """Velocity-sampling parameters for DWA / VO.

    Field-compatible with the path-planning stack's
    ``LocalPlannerConfig`` - either can be passed wherever this type is
    expected (the consumers only read attributes).
    """
    max_speed: float = 0.8             # m/s
    min_speed: float = 0.0             # m/s (no reversing by default)
    max_yaw_rate: float = 1.5          # rad/s
    max_accel: float = 0.6             # m/s^2
    max_yaw_accel: float = 2.0         # rad/s^2
    dt: float = 0.1                    # control period (s)
    horizon: float = 2.5               # rollout length (s)
    speed_samples: int = 7
    yaw_samples: int = 11

    # Scoring weights.
    weight_heading: float = 1.2
    weight_clearance: float = 0.6
    weight_speed: float = 0.4
    weight_progress: float = 0.8   # rewards closing distance to goal

    # Safety.
    robot_radius: float = 0.20         # circumscribed radius (m)
    clearance_cap: float = 1.0         # clearance saturation (m)
