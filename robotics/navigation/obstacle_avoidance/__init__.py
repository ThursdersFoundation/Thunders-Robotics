"""Facade for the obstacle_avoidance subpackage (same API as the facade
module ``navigation/obstacle_avoidance.py``)."""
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
