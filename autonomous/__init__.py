"""Thunders Robotics autonomous navigation stack.

Subpackages
-----------
- ``localization``        pose estimation (odometry, KF/EKF, MCL, fusion)
- ``mapping``             occupancy mapping, SLAM, persistence
- ``path_planning``       A*/Dijkstra/RRT/RRT*, local planner, smoothing
- ``obstacle_avoidance``  detection, tracking, DWA/VO/fields, e-stop
- ``navigation``          mission manager, state machine, pure pursuit

Import the subpackage you need, e.g.::

    from autonomous.navigation import NavigationManager

Only ``numpy`` is required; PyYAML (configs) and matplotlib
(visualization) are optional.
"""

__version__ = "1.0.0"
__team__ = "Thunders Robotics"
