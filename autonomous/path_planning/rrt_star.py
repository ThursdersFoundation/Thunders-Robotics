"""RRT* - asymptotically optimal RRT.

Adds two refinements over plain RRT:
* **Choose parent**: a new node attaches to the cheapest nearby vertex,
  not the nearest one.
* **Rewire**: nearby vertices re-attach through the new node when that
  lowers their cost from the root.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import List, Optional

from ..localization.pose_estimator import Point2D
from ..mapping.occupancy_grid import OccupancyGrid
from .planner_config import GlobalPlannerConfig, PathResult, path_length
from .rrt import RRTPlanner


class RRTStarPlanner(RRTPlanner):
    """Optimal-variant RRT (Karaman & Lavalle, 2011)."""

    def plan(self, start: Point2D, goal: Point2D,
             grid: OccupancyGrid) -> PathResult:
        cfg = self.config
        if self._cell_blocked(grid, start):
            return PathResult(False, planner="rrt_star", message="start blocked")
        if self._cell_blocked(grid, goal):
            return PathResult(False, planner="rrt_star", message="goal blocked")

        x_min = grid.origin.x
        x_max = grid.origin.x + grid.width * grid.resolution
        y_min = grid.origin.y
        y_max = grid.origin.y + grid.height * grid.resolution

        nodes: List[Point2D] = [start]
        parents: List[int] = [-1]
        costs: List[float] = [0.0]
        best_goal_idx: Optional[int] = None
        best_goal_cost = math.inf

        for iteration in range(cfg.rrt_max_iterations):
            if self._rng.random() < cfg.rrt_goal_bias:
                sample = Point2D(goal.x, goal.y)
            else:
                sample = Point2D(self._rng.uniform(x_min, x_max),
                                 self._rng.uniform(y_min, y_max))

            nearest_idx = self._nearest(nodes, sample)
            new_node = self._steer(nodes[nearest_idx], sample,
                                   cfg.rrt_step_size)
            if self._cell_blocked(grid, new_node):
                continue

            # 1. Choose the best (cheapest) parent among nearby vertices.
            parent_idx = self._choose_parent(grid, nodes, costs, nearest_idx,
                                             new_node)
            if parent_idx is None:
                continue
            if not self._segment_free(grid, nodes[parent_idx], new_node):
                continue

            nodes.append(new_node)
            parents.append(parent_idx)
            costs.append(costs[parent_idx]
                         + nodes[parent_idx].distance_to(new_node))
            new_idx = len(nodes) - 1

            # 2. Rewire neighbours that get cheaper through the new node.
            self._rewire(grid, nodes, parents, costs, new_idx)

            # 3. Track the best connection to the goal.
            dist_to_goal = new_node.distance_to(goal)
            if (dist_to_goal <= cfg.rrt_goal_tolerance
                    and self._segment_free(grid, new_node, goal)):
                goal_cost = costs[new_idx] + dist_to_goal
                if goal_cost < best_goal_cost:
                    best_goal_cost = goal_cost
                    best_goal_idx = new_idx

        if best_goal_idx is None:
            return PathResult(False, planner="rrt_star",
                              nodes_expanded=len(nodes),
                              message="iteration limit reached, no goal connection")
        path = self._trace(nodes, parents, best_goal_idx)
        path.append(Point2D(goal.x, goal.y))
        return PathResult.from_path(path, "rrt_star",
                                    nodes_expanded=len(nodes),
                                    message=f"cost {best_goal_cost:.2f}")

    # ------------------------------------------------------------------ #
    def _choose_parent(self, grid, nodes, costs, nearest_idx, new_node
                       ) -> Optional[int]:
        cfg = self.config
        radius = cfg.rrt_star_neighbour_radius
        best_idx = None
        best_cost = math.inf
        for idx, node in enumerate(nodes):
            d = node.distance_to(new_node)
            if d > radius:
                continue
            if not self._segment_free(grid, node, new_node):
                continue
            candidate = costs[idx] + d
            if candidate < best_cost:
                best_cost, best_idx = candidate, idx
        # Fall back to the nearest node when the neighbourhood is empty
        # (can happen early in the run).
        if best_idx is None and nearest_idx is not None:
            return nearest_idx
        return best_idx

    def _rewire(self, grid, nodes, parents, costs, new_idx) -> None:
        cfg = self.config
        radius = cfg.rrt_star_neighbour_radius
        new_node = nodes[new_idx]
        for idx, node in enumerate(nodes):
            if idx == new_idx or parents[new_idx] == idx:
                continue
            d = node.distance_to(new_node)
            if d > radius:
                continue
            through_new = costs[new_idx] + d
            if through_new < costs[idx] - 1e-9 and \
                    self._segment_free(grid, new_node, node):
                costs[idx] = through_new
                parents[idx] = new_idx
                self._propagate_cost(nodes, parents, costs, idx)

    def _propagate_cost(self, nodes, parents, costs, changed_idx) -> None:
        """Depth-first cost fix-up after a rewire (no cycles by design)."""
        for idx in range(len(nodes)):
            if parents[idx] == changed_idx:
                costs[idx] = costs[changed_idx] + \
                    nodes[changed_idx].distance_to(nodes[idx])
                self._propagate_cost(nodes, parents, costs, idx)
