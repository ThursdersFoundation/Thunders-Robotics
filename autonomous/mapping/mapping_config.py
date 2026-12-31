"""Configuration for the mapping subsystem.

Defaults mirror ``autonomous/config/mapping.yaml``.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple


@dataclass
class MappingConfig:
    # Grid geometry.
    resolution: float = 0.10              # metres / cell
    map_width_cells: int = 400
    map_height_cells: int = 400
    map_origin: Tuple[float, float, float] = (-20.0, -20.0, 0.0)

    # Sensor model.
    max_range: float = 10.0               # metres
    min_range: float = 0.05
    p_hit: float = 0.70                   # occupancy prob of a hit cell
    p_miss: float = 0.40                  # occupancy prob of a miss cell
    log_odds_cap: float = 5.0

    # SLAM scan matching.
    match_linear_window: float = 0.30     # +/- metres searched around prediction
    match_linear_step: float = 0.05
    match_angle_window: float = 0.15      # +/- radians
    match_angle_step: float = 0.03
    match_prior_weight: float = 0.05      # penalty per metre of correction
    min_match_points: int = 8             # beams needed to attempt matching

    # Initial pose for SLAM.
    initial_x: float = 0.0
    initial_y: float = 0.0
    initial_theta: float = 0.0

    # Map maintenance.
    forgetting_factor: float = 1.0        # <1 fades evidence over time

    # ------------------------------------------------------------------ #
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "MappingConfig":
        valid = {f for f in cls.__dataclass_fields__}
        kwargs = {k: v for k, v in data.items() if k in valid}
        if isinstance(kwargs.get("map_origin"), (list, tuple)):
            kwargs["map_origin"] = tuple(kwargs["map_origin"])
        return cls(**kwargs)

    @classmethod
    def from_yaml(cls, path: str) -> "MappingConfig":
        from ..localization.localization_config import load_yaml_dict
        return cls.from_dict(load_yaml_dict(path))
