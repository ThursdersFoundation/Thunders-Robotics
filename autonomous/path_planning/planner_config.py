"""Planner configuration and shared result types.

Defaults mirror ``autonomous/config/path_planning.yaml``.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from ..localization.pose_estimator import Point2D


@dataclass
class PathResult:
    """Uniform result container for every planner."""

    success: bool
    path: List[Point2D] = field(default_factory=list)
    length: float = 0.0
    planner: str = ""
    nodes_expanded: int = 0
    message: str = ""

    @property
    def goal(self) -> Optional[Point2D]:
        return self.path[-1] if self.path else None

    @staticmethod
    def from_path(path: List[Point2D], planner: str,
                  nodes_expanded: int = 0, message: str = "ok"
                  ) -> "PathResult":
        return PathResult(success=bool(path), path=path,
                          length=path_length(path), planner=planner,
                          nodes_expanded=nodes_expanded, message=message)

    def __bool__(self) -> bool:
        return self.success


def path_length(path: List[Point2D]) -> float:
    """Total Euclidean length of a polyline."""
    return sum(path[i].distance_to(path[i + 1])
               for i in range(len(path) - 1))


@dataclass
class GlobalPlannerConfig:
    # Which algorithm: "astar", "dijkstra", "rrt", "rrt_star".
    method: str = "astar"

    # Grid search behaviour.
    allow_unknown: bool = False        # plan through unobserved cells?
    diagonal_moves: bool = True        # 8-connected vs 4-connected
    max_expansions: int = 200_000      # safety valve against huge maps

    # Inflate obstacles by this radius before planning (metres).
    inflation_radius: float = 0.0

    # RRT family.
    rrt_max_iterations: int = 5000
    rrt_step_size: float = 0.30        # metres per extension
    rrt_goal_tolerance: float = 0.35   # metres - when to stop
    rrt_goal_bias: float = 0.10        # fraction of samples at the goal
    rrt_star_neighbour_radius: float = 0.80
    rrt_seed: Optional[int] = None

    # Post-processing.
    shortcut_paths: bool = True
    smooth_iterations: int = 100

    # ------------------------------------------------------------------ #
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "GlobalPlannerConfig":
        valid = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in data.items() if k in valid})

    @classmethod
    def from_yaml(cls, path: str) -> "GlobalPlannerConfig":
        from ..localization.localization_config import load_yaml_dict
        return cls.from_dict(load_yaml_dict(path))


@dataclass
class LocalPlannerConfig:
    # Dynamic window (DWA) parameters.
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
    clearance_cap: float = 1.0         # clearance beyond this scores max (m)

    # ------------------------------------------------------------------ #
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "LocalPlannerConfig":
        valid = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in data.items() if k in valid})

    @classmethod
    def from_yaml(cls, path: str) -> "LocalPlannerConfig":
        from ..localization.localization_config import load_yaml_dict
        return cls.from_dict(load_yaml_dict(path))


@dataclass
class PlannerConfig:
    """Aggregate configuration for the planning stack."""
    global_planner: GlobalPlannerConfig = field(
        default_factory=GlobalPlannerConfig)
    local_planner: LocalPlannerConfig = field(
        default_factory=LocalPlannerConfig)

    @classmethod
    def from_yaml(cls, path: str) -> "PlannerConfig":
        from ..localization.localization_config import load_yaml_dict
        data = load_yaml_dict(path)
        return cls(
            global_planner=GlobalPlannerConfig.from_dict(
                data.get("global_planner", {})),
            local_planner=LocalPlannerConfig.from_dict(
                data.get("local_planner", {})),
        )
