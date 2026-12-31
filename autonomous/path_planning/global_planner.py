"""Global planner - algorithm-agnostic façade for route-level planning.

Selects between A*, Dijkstra, RRT and RRT* based on configuration,
optionally inflates obstacles and post-processes paths (shortcutting +
smoothing) so the controller receives a clean, executable trajectory.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from typing import Optional

from ..localization.pose_estimator import Point2D
from ..mapping.occupancy_grid import OccupancyGrid
from .planner_config import GlobalPlannerConfig, PathResult, path_length
from .a_star import AStarPlanner
from .dijkstra import DijkstraPlanner
from .rrt import RRTPlanner
from .rrt_star import RRTStarPlanner
from .path_smoothing import PathSmoother


class GlobalPlanner:
    """Dispatches to a concrete planner and post-processes the result."""

    PLANNERS = ("astar", "dijkstra", "rrt", "rrt_star")

    def __init__(self, config: Optional[GlobalPlannerConfig] = None):
        self.config = config if config is not None else GlobalPlannerConfig()
        self._a_star = AStarPlanner(self.config)
        self._dijkstra = DijkstraPlanner(self.config)
        self._rrt = RRTPlanner(self.config)
        self._rrt_star = RRTStarPlanner(self.config)
        self._smoother = PathSmoother()
        self.last_result: Optional[PathResult] = None

    # ------------------------------------------------------------------ #
    def plan(self, start: Point2D, goal: Point2D, grid: OccupancyGrid,
             method: Optional[str] = None) -> PathResult:
        """Plan from ``start`` to ``goal`` on ``grid``.

        ``method`` overrides the configured algorithm for this call.
        """
        method = (method or self.config.method).lower()
        if method not in self.PLANNERS:
            raise ValueError(f"unknown planner method {method!r}; "
                             f"expected one of {self.PLANNERS}")

        working_grid = grid
        if self.config.inflation_radius > 0.0:
            working_grid = grid.inflate(self.config.inflation_radius)

        if method == "astar":
            result = self._a_star.plan(start, goal, working_grid)
        elif method == "dijkstra":
            result = self._dijkstra.plan(start, goal, working_grid)
        elif method == "rrt":
            result = self._rrt.plan(start, goal, working_grid)
        else:
            result = self._rrt_star.plan(start, goal, working_grid)

        if result.success and self.config.shortcut_paths and \
                len(result.path) > 2:
            smoothed = self._smoother.smooth(
                result.path, working_grid,
                weight_data=0.2, weight_smooth=0.3,
                tolerance=1e-3,
                max_iterations=self.config.smooth_iterations)
            if smoothed and path_length(smoothed) <= \
                    path_length(result.path) * 1.05:
                result = PathResult.from_path(
                    smoothed, result.planner,
                    nodes_expanded=result.nodes_expanded,
                    message=result.message + " (smoothed)")

        self.last_result = result
        return result

    def plan_with_method(self, start: Point2D, goal: Point2D,
                         grid: OccupancyGrid, method: str) -> PathResult:
        """Explicit-method convenience wrapper (e.g. for benchmarks)."""
        return self.plan(start, goal, grid, method=method)
