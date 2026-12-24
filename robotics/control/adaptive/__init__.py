"""Adaptive control subpackage facade."""
from robotics.control.adaptive.adaptive_control import MRACFirstOrder  # noqa: F401
from robotics.control.adaptive.gain_scheduling import GainScheduler  # noqa: F401

__all__ = ["MRACFirstOrder", "GainScheduler"]
