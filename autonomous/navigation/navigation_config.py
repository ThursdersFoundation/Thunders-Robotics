"""Configuration for the navigation subsystem.

Aggregates the controller parameters plus the sub-system configs so one
YAML file (``autonomous/config/navigation.yaml``) configures the whole
stack.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Optional

from ..path_planning.planner_config import (GlobalPlannerConfig,
                                            LocalPlannerConfig)
from ..obstacle_avoidance.obstacle_config import ObstacleConfig


@dataclass
class ControllerConfig:
    # Pure pursuit.
    lookahead_distance: float = 0.60      # m along the path
    min_lookahead: float = 0.25           # m when close to the goal
    max_speed: float = 0.80               # m/s
    max_yaw_rate: float = 1.50            # rad/s
    curvature_slowdown: float = 1.20      # speed factor: v / (1 + k*|κ|)
    rotate_threshold: float = 1.20        # rad; rotate in place beyond this
    goal_xy_tolerance: float = 0.15       # m
    goal_yaw_tolerance: float = 0.15      # rad (skipped when None)
    final_yaw_slow_speed: float = 0.4     # rad/s while aligning at the goal
    robot_radius: float = 0.20            # m, for line-of-sight checks

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "ControllerConfig":
        valid = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in data.items() if k in valid})


@dataclass
class NavigationConfig:
    controller: ControllerConfig = field(default_factory=ControllerConfig)
    # Inflating obstacles by ~2x the robot radius keeps planned paths
    # away from walls - pure pursuit cuts corners, so it needs margin.
    global_planner: GlobalPlannerConfig = field(default_factory=lambda:
                                                GlobalPlannerConfig(
                                                    inflation_radius=0.40))
    local_planner: LocalPlannerConfig = field(
        default_factory=LocalPlannerConfig)
    obstacles: ObstacleConfig = field(default_factory=ObstacleConfig)

    # Mission behaviour.
    replan_interval: float = 2.0          # s between preventive replans
    stuck_timeout: float = 3.0            # s without progress => recover
    stuck_progress_tolerance: float = 0.05  # m of movement that counts
    recovery_duration: float = 1.0        # s of reversing in RECOVERING
    recovery_speed: float = -0.25         # m/s while recovering
    path_deviation_tolerance: float = 0.75  # m off-path => replan (pure
                                            # pursuit cuts corners, so this
                                            # must exceed the lookahead)

    # ------------------------------------------------------------------ #
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "NavigationConfig":
        base = {k: v for k, v in data.items()
                if k in {f for f in cls.__dataclass_fields__}}
        kwargs: Dict[str, Any] = dict(base)
        if "controller" in data:
            kwargs["controller"] = ControllerConfig.from_dict(
                data["controller"])
        for key, cls_type in (("global_planner", GlobalPlannerConfig),
                              ("local_planner", LocalPlannerConfig),
                              ("obstacles", ObstacleConfig)):
            if key in data and isinstance(data[key], dict):
                kwargs[key] = cls_type.from_dict(data[key])
        return cls(**kwargs)

    @classmethod
    def from_yaml(cls, path: str) -> "NavigationConfig":
        from ..localization.localization_config import load_yaml_dict
        data = load_yaml_dict(path)
        # Accept both flat files and nested ones (with a `navigation:` root).
        if "navigation" in data and isinstance(data["navigation"], dict):
            data = data["navigation"]
        return cls.from_dict(data)
