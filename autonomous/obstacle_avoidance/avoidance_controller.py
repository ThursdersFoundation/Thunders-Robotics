"""Avoidance controller - strategy dispatcher and safety supervisor.

Per control cycle, in priority order:

1. **Emergency stop** - braking corridor occupied => hard (0, 0).
2. **Velocity Obstacle** - when dynamic tracks are present.
3. **DWA** - default when a grid map is available.
4. **Potential field** - fallback with no map (goal + tracks only).

Commands are low-pass filtered so strategy switches never step the
motor controllers.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence

from ..localization.pose_estimator import Point2D, Pose, Twist
from ..mapping.occupancy_grid import OccupancyGrid
from .obstacle_config import ObstacleConfig, DynamicWindowConfig
from .dynamic_window_approach import DynamicWindowApproach
from .potential_field import PotentialField, PotentialFieldConfig
from .velocity_obstacle import VelocityObstacle
from .emergency_stop import EmergencyStop
from .obstacle_tracker import TrackedObstacle


class AvoidanceController:
    """Unified per-cycle avoidance command.

    ``velocity_config`` supplies the DWA/VO parameters; the
    path-planning stack's ``LocalPlannerConfig`` is field-compatible
    and can be passed directly to share one parameter set.
    """

    METHODS = ("dwa", "potential_field", "velocity_obstacle")

    def __init__(self, config: Optional[ObstacleConfig] = None,
                 velocity_config: Optional[DynamicWindowConfig] = None):
        self.config = config if config is not None else ObstacleConfig()
        self.local_config = velocity_config if velocity_config is not None \
            else self.config.to_dynamic_window_config()

        self.emergency = EmergencyStop(self.config,
                                       self.local_config.robot_radius)
        self._dwa = DynamicWindowApproach(self.local_config)
        self._vo = VelocityObstacle(self.local_config)
        self._field = PotentialField(PotentialFieldConfig(
            max_speed=self.local_config.max_speed,
            max_yaw_rate=self.local_config.max_yaw_rate))
        self._last_command = Twist()
        self.last_method = "none"

    # ------------------------------------------------------------------ #
    def compute_command(self, pose: Pose, twist: Twist, goal: Point2D,
                        grid: Optional[OccupancyGrid] = None,
                        tracks: Optional[Sequence[TrackedObstacle]] = None
                        ) -> Twist:
        tracks = list(tracks or [])
        command, method = self._select(pose, twist, goal, grid, tracks)
        smooth = self.config.command_smoothing
        if 0.0 <= smooth < 1.0:
            command = Twist(
                smooth * self._last_command.linear + (1 - smooth) * command.linear,
                smooth * self._last_command.angular + (1 - smooth) * command.angular)
        self._last_command = command
        self.last_method = method
        return command

    def _select(self, pose, twist, goal, grid, tracks):
        # 1. Emergency stop has absolute priority.
        state = self.emergency.update(pose, twist, grid, tracks)
        if state.triggered:
            return Twist(0.0, 0.0), "emergency_stop"

        # 2. Dynamic obstacles => velocity obstacles.
        dynamic = [t for t in tracks
                   if t.speed > self.config.dynamic_speed_threshold]
        if dynamic:
            result = self._vo.compute(pose, twist, goal, dynamic, grid)
            if result.feasible:
                return result.command, "velocity_obstacle"

        # 3. Map available => DWA (which also considers static tracks).
        if grid is not None:
            result = self._dwa.compute(pose, twist, goal, grid, tracks)
            if result.feasible:
                return result.command, "dwa"
            # DWA blocked everywhere (narrow clutter): fall through to
            # the potential field, whose tangential escape can slide
            # the robot around obstacles the window cannot clear.
            field_cmd = self._field.compute_command(
                pose, goal, dt=self.local_config.dt, grid=grid,
                tracks=tracks)
            if abs(field_cmd.linear) > 1e-6 or abs(field_cmd.angular) > 1e-6:
                return field_cmd, "potential_field"
            return Twist(0.0, 0.0), "dwa_blocked"

        # 4. No map: potential field on goal + tracks.
        return self._field.compute_command(pose, goal,
                                           dt=self.local_config.dt,
                                           grid=None,
                                           tracks=tracks), "potential_field"

    # ------------------------------------------------------------------ #
    def reset(self) -> None:
        self.emergency.reset()
        self._field.reset()
        self._last_command = Twist()
        self.last_method = "none"
