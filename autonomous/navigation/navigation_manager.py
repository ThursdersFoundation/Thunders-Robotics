"""Navigation manager - the autonomous stack's top-level orchestrator.

Ties the whole system together per control cycle:

1. plan a global path (A*/Dijkstra/RRT*) to the goal,
2. track it with pure pursuit,
3. hand over to the avoidance controller when obstacles interfere,
4. replan when blocked or off-course, recover when stuck,
5. sequence waypoint missions and named routes.

Higher-level code (teleop bridge, ROS node, game strategy) only talks
to this class.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
import time
from typing import List, Optional, Sequence, Tuple

from ..localization.pose_estimator import Point2D, Pose, Twist
from ..mapping.occupancy_grid import OccupancyGrid
from ..path_planning.global_planner import GlobalPlanner
from ..path_planning.planner_config import GlobalPlannerConfig
from ..obstacle_avoidance.avoidance_controller import AvoidanceController
from ..obstacle_avoidance.collision_prediction import CollisionPrediction
from ..obstacle_avoidance.obstacle_config import ObstacleConfig
from ..obstacle_avoidance.obstacle_tracker import TrackedObstacle
from .navigation_config import NavigationConfig
from .navigation_controller import ControlCommand, PurePursuitController
from .navigation_state import (NavigationState, NavigationStateMachine)
from .waypoint_manager import Waypoint, WaypointManager
from .route_manager import RouteManager


class NavigationManager:
    """Mission-level autonomy: goal -> path -> tracking -> safety."""

    def __init__(self, config: Optional[NavigationConfig] = None,
                 global_planner: Optional[GlobalPlanner] = None,
                 controller: Optional[PurePursuitController] = None,
                 avoidance: Optional[AvoidanceController] = None):
        self.config = config if config is not None else NavigationConfig()
        self.planner = global_planner if global_planner is not None \
            else GlobalPlanner(self.config.global_planner)
        self.controller = controller if controller is not None \
            else PurePursuitController(self.config.controller)
        self.avoidance = avoidance if avoidance is not None \
            else AvoidanceController(self.config.obstacles,
                                     self.config.local_planner)

        self.machine = NavigationStateMachine()
        self.route_manager = RouteManager()
        self.waypoints = WaypointManager()
        self._predictor = CollisionPrediction(
            robot_radius=self.config.local_planner.robot_radius,
            horizon=2.5)

        self._grid: Optional[OccupancyGrid] = None
        self._goal: Optional[Waypoint] = None
        self._path: List[Point2D] = []
        self._last_plan_time: Optional[float] = None
        self._progress_marks: List[Tuple[float, float, float]] = []
        self._recovery_started: Optional[float] = None
        self._recovery_count = 0
        self._recovery_goal_dist: Optional[float] = None
        self._goal_dist_last = math.inf
        self._avoid_started: Optional[float] = None
        self._sim_time = 0.0
        self._clock = time.monotonic()
        self.max_recoveries = 3          # consecutive failures => ERROR
        self.stats = {"plans": 0, "replans": 0, "recoveries": 0,
                      "avoidance_cycles": 0}

    # ------------------------------------------------------------------ #
    # Mission setup
    # ------------------------------------------------------------------ #
    def set_map(self, grid: Optional[OccupancyGrid]) -> None:
        self._grid = grid

    def go_to(self, x: float, y: float, yaw: Optional[float] = None) -> None:
        """Single-goal mission."""
        self.waypoints.clear()
        self._goal = Waypoint.at(x, y, yaw)
        self._begin_mission()

    def follow_waypoints(self, waypoints: Sequence[Waypoint]) -> None:
        """Multi-leg mission from an explicit waypoint list."""
        self.waypoints.clear()
        for waypoint in waypoints:
            self.waypoints.add(waypoint)
        self._goal = self.waypoints.current
        self._begin_mission()

    def follow_route(self, name: str) -> bool:
        """Start a stored route by name (see :class:`RouteManager`)."""
        if not self.route_manager.start_route(name):
            return False
        runner = self.route_manager.runner
        self.waypoints.clear()
        if runner is not None:
            for waypoint in runner.remaining():
                self.waypoints.add(waypoint)
        self._goal = self.waypoints.current
        self._begin_mission()
        return True

    def _begin_mission(self) -> None:
        self._path = []
        self._last_plan_time = None
        self._progress_marks = []
        self._recovery_started = None
        self._recovery_count = 0
        self._recovery_goal_dist = None
        self._goal_dist_last = math.inf
        self._avoid_started = None
        self.avoidance.reset()
        if self._goal is not None:
            self.machine.transition_to(NavigationState.PLANNING)

    def cancel(self) -> None:
        self.machine.transition_to(NavigationState.IDLE)
        self._goal = None
        self.waypoints.clear()
        self.route_manager.stop()
        self._path = []

    def pause(self) -> None:
        if self.machine.can_transition(NavigationState.PAUSED):
            self.machine.transition_to(NavigationState.PAUSED)

    def resume(self) -> None:
        if self.machine.state is NavigationState.PAUSED:
            self.machine.transition_to(NavigationState.PLANNING)

    # ------------------------------------------------------------------ #
    # Main loop
    # ------------------------------------------------------------------ #
    def update(self, pose: Pose, twist: Twist,
               grid: Optional[OccupancyGrid] = None,
               tracks: Optional[Sequence[TrackedObstacle]] = None,
               dt: Optional[float] = None) -> ControlCommand:
        """One autonomy cycle; call at control rate.

        ``grid``/``tracks`` override the stored map / obstacle tracks
        when provided.  Pass ``dt`` to drive the internal timers
        (recovery, stuck watchdog, replan throttle) with simulated time
        instead of the wall clock - used in tests and replayed logs.
        """
        if grid is not None:
            self._grid = grid
        tracks = list(tracks) if tracks is not None else None
        if dt is not None:
            self._sim_time += dt
            self._clock = self._sim_time
        else:
            self._clock = time.monotonic()

        state = self.machine.state
        if state is NavigationState.IDLE:
            return ControlCommand(0.0, 0.0, reason="idle")
        if state is NavigationState.PAUSED:
            return ControlCommand(0.0, 0.0, reason="paused")
        if state is NavigationState.ERROR:
            return ControlCommand(0.0, 0.0, reason="error")

        if state is NavigationState.PLANNING:
            return self._handle_planning(pose, twist, tracks)
        if state is NavigationState.FOLLOWING:
            return self._handle_following(pose, twist, tracks)
        if state is NavigationState.AVOIDING:
            return self._handle_avoiding(pose, twist, tracks)
        if state is NavigationState.RECOVERING:
            return self._handle_recovering(pose, twist)
        if state is NavigationState.GOAL_REACHED:
            return ControlCommand(0.0, 0.0, done=True, reason="goal reached")
        return ControlCommand(0.0, 0.0, reason=f"unhandled {state.name}")

    # ------------------------------------------------------------------ #
    # State handlers
    # ------------------------------------------------------------------ #
    def _handle_planning(self, pose: Pose, twist: Twist, tracks
                         ) -> ControlCommand:
        if self._goal is None:
            self.machine.transition_to(NavigationState.IDLE)
            return ControlCommand(0.0, 0.0, reason="no goal")

        if self._grid is None:
            # No map: straight-line pursuit of the goal (the avoidance
            # layer still guards against tracked obstacles).
            self._path = [Point2D(pose.x, pose.y), self._goal.position]
            self._last_plan_time = self._clock
            self.machine.transition_to(NavigationState.FOLLOWING)
            return ControlCommand(0.0, 0.0, reason="direct pursuit")

        start = Point2D(pose.x, pose.y)
        goal = self._goal.position

        # Plan on the map with tracked obstacles stamped in, so the
        # global path bends around them instead of through them (the
        # avoidance layer then only handles surprises between replans).
        planning_grid = self._grid
        if tracks:
            planning_grid = self._stamp_tracks(self._grid, tracks, goal)
        result = self.planner.plan(start, goal, planning_grid)
        if not result.success and planning_grid is not self._grid:
            # Tracked obstacles made the problem unsolvable (e.g. one
            # sits across the corridor): fall back to the raw map.
            result = self.planner.plan(start, goal, self._grid)
        self.stats["plans"] += 1
        if result.success:
            self._path = result.path
            self._last_plan_time = self._clock
            self._progress_marks = []
            self.machine.transition_to(NavigationState.FOLLOWING)
            return ControlCommand(0.0, 0.0, reason="plan ready")
        self.machine.transition_to(NavigationState.ERROR)
        return ControlCommand(0.0, 0.0, reason=f"planning failed: "
                                               f"{result.message}")

    def _handle_following(self, pose: Pose, twist: Twist, tracks
                          ) -> ControlCommand:
        # Goal check first (single goal or mission bookkeeping).
        if self._mission_goal_reached(pose):
            self._advance_mission(pose)
            if self._goal is None:
                self.machine.transition_to(NavigationState.GOAL_REACHED)
                return ControlCommand(0.0, 0.0, done=True,
                                      reason="mission complete")
            self.machine.transition_to(NavigationState.PLANNING)
            return ControlCommand(0.0, 0.0, reason="next waypoint")

        # Safety: let the avoidance layer veto/override first.
        avoidance_command = self.avoidance.compute_command(
            pose, twist, self._carrot_goal(pose), self._grid, tracks)
        if self.avoidance.emergency.triggered:
            self._avoid_started = self._clock
            self.machine.transition_to(NavigationState.AVOIDING)
            self.stats["avoidance_cycles"] += 1
            return ControlCommand(avoidance_command.linear,
                                  avoidance_command.angular,
                                  reason="emergency avoidance")

        # Off-course or blocked?  Replan (throttled by interval).
        if self._needs_replan(pose):
            self.stats["replans"] += 1
            self.machine.transition_to(NavigationState.PLANNING)
            return ControlCommand(0.0, 0.0, reason="replanning")

        self.controller.set_goal_yaw(self._goal.yaw)
        command = self.controller.compute_command(pose, twist, self._path,
                                                  self._grid)

        # Predictive avoidance: if our command would hit a tracked
        # obstacle soon, let the local avoidance layer steer instead.
        avoiding_locally = False
        if tracks:
            risks = self._predictor.predict_with_command(
                pose, command.twist, tracks)
            if risks:
                avoiding_locally = True
                command = ControlCommand(
                    avoidance_command.linear, avoidance_command.angular,
                    reason=f"local avoidance (track {risks[0].track_id})")

        # Stuck watchdog (bounded retries; lenient while the avoidance
        # layer owns the command, since detours legitimately slow down).
        if self._is_stuck(pose, factor=3.0 if avoiding_locally else 1.0):
            return self._enter_recovery("stuck")

        if command.done:
            self._advance_mission(pose)
            if self._goal is None:
                self.machine.transition_to(NavigationState.GOAL_REACHED)
                return ControlCommand(0.0, 0.0, done=True,
                                      reason="mission complete")
            self.machine.transition_to(NavigationState.PLANNING)
            return ControlCommand(0.0, 0.0, reason="next waypoint")
        return command

    def _handle_avoiding(self, pose: Pose, twist: Twist, tracks
                         ) -> ControlCommand:
        avoidance_command = self.avoidance.compute_command(
            pose, twist, self._carrot_goal(pose), self._grid, tracks)
        self.stats["avoidance_cycles"] += 1
        if not self.avoidance.emergency.triggered:
            # Danger passed: re-enter following (replan if we deviated).
            _, _, deviation = self._path_deviation(pose)
            if deviation > self.config.path_deviation_tolerance:
                self.stats["replans"] += 1
                self.machine.transition_to(NavigationState.PLANNING)
            else:
                self.machine.transition_to(NavigationState.FOLLOWING)
            return ControlCommand(0.0, 0.0, reason="avoidance over")
        if self._clock - (self._avoid_started or self._clock) \
                >= self.config.stuck_timeout:
            # Emergency latched too long: back out and try another way.
            return self._enter_recovery("avoidance deadlocked")
        return ControlCommand(avoidance_command.linear,
                              avoidance_command.angular,
                              reason="avoiding")

    def _handle_recovering(self, pose: Pose, twist: Twist
                           ) -> ControlCommand:
        if self._recovery_started is None:
            self._recovery_started = self._clock
        if self._clock - self._recovery_started >= self.config.recovery_duration:
            self._recovery_started = None
            self.machine.transition_to(NavigationState.PLANNING)
            return ControlCommand(0.0, 0.0, reason="recovery done")
        return ControlCommand(self.config.recovery_speed, 0.0,
                              reason="recovering")

    # ------------------------------------------------------------------ #
    # Helpers
    # ------------------------------------------------------------------ #
    @staticmethod
    def _stamp_tracks(grid: OccupancyGrid, tracks, goal: Point2D,
                      margin: float = 0.05) -> OccupancyGrid:
        """Clone ``grid`` with each tracked obstacle marked occupied.

        Tracks overlapping the goal are skipped so the planner can
        still finish the mission once the obstacle clears out.
        """
        stamped = grid.clone()
        for track in tracks:
            if track.position.distance_to(goal) < 0.6:
                continue
            radius_cells = int(math.ceil((track.radius + margin)
                                         / grid.resolution))
            col, row = stamped.world_to_grid(track.position.x,
                                             track.position.y)
            for r in range(max(0, row - radius_cells),
                           min(stamped.height, row + radius_cells + 1)):
                for c in range(max(0, col - radius_cells),
                               min(stamped.width, col + radius_cells + 1)):
                    stamped.set_cell(c, r, 100)
        return stamped

    def _enter_recovery(self, cause: str) -> ControlCommand:
        """Bounded recovery: too many *consecutive* retries aborts."""
        if self._recovery_goal_dist is not None and self._goal is not None \
                and self._recovery_goal_dist - self._goal_dist_last \
                > self.config.stuck_progress_tolerance * 4:
            self._recovery_count = 0  # real progress since last recovery
        self._recovery_count += 1
        self._recovery_goal_dist = self._goal_dist_last
        self.stats["recoveries"] += 1
        if self._recovery_count >= self.max_recoveries:
            self.machine.transition_to(NavigationState.ERROR)
            return ControlCommand(0.0, 0.0,
                                  reason=f"recovery limit ({cause})")
        self.machine.transition_to(NavigationState.RECOVERING)
        return ControlCommand(0.0, 0.0, reason=f"{cause} - recovering")

    def _mission_goal_reached(self, pose: Pose) -> bool:
        if self._goal is None:
            return True
        xy_ok = math.hypot(self._goal.position.x - pose.x,
                           self._goal.position.y - pose.y) <= \
            self._goal.tolerance
        yaw_ok = self._goal.yaw is None or \
            abs(pose.angular_distance_to(
                Pose(0.0, 0.0, self._goal.yaw))) <= 0.2
        return xy_ok and yaw_ok

    def _advance_mission(self, pose: Pose) -> None:
        """Mark the current leg done and load the next one (if any)."""
        if self.waypoints.waypoints:
            self.waypoints.update(pose)
            nxt = self.waypoints.current
        else:
            nxt = None
        self._goal = nxt
        self._recovery_count = 0  # progress made: give retries back

    def _carrot_goal(self, pose: Pose) -> Point2D:
        """Local goal for the avoidance layer: a point ahead on the path."""
        if len(self._path) >= 2:
            from . import navigation_utils as nav_utils
            return nav_utils.lookahead_point(self._path, pose, 1.0)
        if self._goal is not None:
            return self._goal.position
        return Point2D(pose.x, pose.y)

    def _path_deviation(self, pose: Pose):
        if len(self._path) < 2:
            return 0, Point2D(pose.x, pose.y), 0.0
        from . import navigation_utils as nav_utils
        return nav_utils.closest_point_on_path(self._path, pose)

    def _needs_replan(self, pose: Pose) -> bool:
        """True when the path is unusable or the robot left it."""
        if len(self._path) < 2:
            return True
        now = self._clock
        if self._last_plan_time is not None and \
                now - self._last_plan_time < self.config.replan_interval:
            interval_ok = False
        else:
            interval_ok = True

        # Deviation check.
        _, _, deviation = self._path_deviation(pose)
        if deviation > self.config.path_deviation_tolerance:
            return True
        # Preventive replan on a timer keeps the path fresh.
        return interval_ok and self._last_plan_time is not None and \
            now - self._last_plan_time >= self.config.replan_interval * 2

    def _is_stuck(self, pose: Pose, factor: float = 1.0) -> bool:
        """True when the goal distance has barely improved for a while.

        Measured against the *goal* (not raw displacement) so slow
        avoidance manoeuvres - which do close distance while curving -
        are not mistaken for being stuck; ``factor`` widens the window
        while the avoidance layer owns the command.
        """
        if self._goal is None:
            return False
        now = self._clock
        goal_dist = math.hypot(self._goal.position.x - pose.x,
                               self._goal.position.y - pose.y)
        self._goal_dist_last = goal_dist
        window = self.config.stuck_timeout * factor
        self._progress_marks.append((now, goal_dist))
        cutoff = now - window
        self._progress_marks = [m for m in self._progress_marks
                                if m[0] >= cutoff]
        if len(self._progress_marks) < 2:
            return False
        first = self._progress_marks[0]
        improvement = first[1] - goal_dist
        span = now - first[0]
        return span >= window * 0.9 and \
            improvement < self.config.stuck_progress_tolerance

    # ------------------------------------------------------------------ #
    def status(self) -> dict:
        return {
            "state": self.machine.state.name,
            "time_in_state": round(self.machine.time_in_state, 2),
            "goal": (self._goal.to_tuple()
                     if self._goal is not None else None),
            "path_length": round(sum(
                self._path[i].distance_to(self._path[i + 1])
                for i in range(len(self._path) - 1)), 2) if self._path else 0.0,
            "waypoints_remaining": len(self.waypoints.remaining()),
            "active_route": self.route_manager.active_route,
            "stats": dict(self.stats),
        }
