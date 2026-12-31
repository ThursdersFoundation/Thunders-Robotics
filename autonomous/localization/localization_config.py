"""Configuration for the localization subsystem.

The dataclass defaults mirror ``autonomous/config/localization.yaml`` so
a fresh robot runs sensibly even without the YAML file present.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Optional


@dataclass
class LocalizationConfig:
    # Estimator backend: "ekf", "particle" or "dead_reckoning".
    estimator: str = "ekf"

    # Geometry (differential drive).
    track_width: float = 0.35          # m between wheels

    # Initial state.
    initial_x: float = 0.0
    initial_y: float = 0.0
    initial_theta: float = 0.0         # rad
    initial_covariance: float = 0.1    # m^2

    # Motion noise.
    sigma_v: float = 0.05              # per sqrt-m travelled
    sigma_w: float = 0.05              # per sqrt-rad rotated
    sigma_theta: float = 0.02          # per sqrt-s (particle filter)

    # Measurement noise.
    position_fix_sigma: float = 0.20   # m (GPS/mocap/SLAM position fix)
    range_sigma: float = 0.15          # m (landmark range)
    bearing_sigma: float = 0.08        # rad (landmark bearing)

    # Particle filter specific.
    num_particles: int = 500
    seed: Optional[int] = None         # set for reproducible runs

    # ------------------------------------------------------------------ #
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "LocalizationConfig":
        valid = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in data.items() if k in valid})

    @classmethod
    def from_yaml(cls, path: str) -> "LocalizationConfig":
        return cls.from_dict(load_yaml_dict(path))


def load_yaml_dict(path: str) -> Dict[str, Any]:
    """Load a flat YAML mapping, falling back to a minimal parser.

    The fallback understands the simple ``key: value`` files shipped in
    ``autonomous/config/`` so the stack does not hard-require PyYAML.
    """
    try:
        import yaml  # type: ignore
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
        return data or {}
    except ImportError:
        return _parse_simple_yaml(path)


def _parse_simple_yaml(path: str) -> Dict[str, Any]:
    parsed: Dict[str, Any] = {}
    with open(path, "r", encoding="utf-8") as handle:
        for raw in handle:
            line = raw.split("#", 1)[0].strip()
            if not line or ":" not in line:
                continue
            key, _, value = line.partition(":")
            parsed[key.strip()] = _coerce(value.strip())
    return parsed


def _coerce(value: str) -> Any:
    if value.startswith("[") and value.endswith("]"):
        inner = value[1:-1].strip()
        return [_coerce(item.strip()) for item in inner.split(",")] if inner else []
    lowered = value.lower()
    if lowered in ("true", "false"):
        return lowered == "true"
    if lowered in ("null", "~", "none", ""):
        return None
    try:
        return int(value)
    except ValueError:
        pass
    try:
        return float(value)
    except ValueError:
        return value.strip("'\"")
