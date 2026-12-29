"""Facade for the obstacle avoidance subpackage.

Re-exports `PotentialField`, `VelocityObstacleNavigator` and
`DynamicWindowApproach`; the sibling ``obstacle_avoidance/`` package
exposes the identical names.
"""
from robotics.navigation.obstacle_avoidance.potential_field import (  # noqa: F401
    PotentialField,
)
from robotics.navigation.obstacle_avoidance.velocity_obstacle import (  # noqa: F401
    VelocityObstacleNavigator,
)
from robotics.navigation.obstacle_avoidance.dynamic_window_approach import (  # noqa: F401
    DynamicWindowApproach,
)

__all__ = ["PotentialField", "VelocityObstacleNavigator",
           "DynamicWindowApproach"]
