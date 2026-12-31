"""Collision checking - footprints vs. grids and tracked obstacles.

Supports circular (default) and polygon footprints.  A pose collides
when any occupied cell (or predicted obstacle disc) intersects the
footprint.  Segment checks ray-cast with Bresenham and sweep the
footprint radius along the ray.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

from ..localization.pose_estimator import Point2D, Pose
from ..mapping.occupancy_grid import OccupancyGrid, bresenham_line
from .obstacle_tracker import TrackedObstacle


@dataclass
class Footprint:
    """Robot body shape; polygon vertices are in the body frame."""
    radius: float = 0.20
    polygon: Optional[List[Point2D]] = None  # None => circle model

    @classmethod
    def circular(cls, radius: float) -> "Footprint":
        return cls(radius=radius)

    def corner_points(self, pose: Pose) -> List[Point2D]:
        """World-frame polygon vertices (or the circle centre alone)."""
        if self.polygon is None:
            return [Point2D(pose.x, pose.y)]
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        return [Point2D(pose.x + c * p.x - s * p.y,
                        pose.y + s * p.x + c * p.y) for p in self.polygon]


class CollisionChecker:
    """Geometric collision queries against a map and obstacle tracks."""

    def __init__(self, footprint: Optional[Footprint] = None,
                 allow_unknown: bool = False):
        self.footprint = footprint if footprint is not None else Footprint()
        self.allow_unknown = allow_unknown

    # ------------------------------------------------------------------ #
    # Grid queries
    # ------------------------------------------------------------------ #
    def is_pose_colliding(self, pose: Pose, grid: OccupancyGrid) -> bool:
        return self._circle_blocked(pose.x, pose.y, grid)

    def is_segment_colliding(self, a: Point2D, b: Point2D,
                             grid: OccupancyGrid) -> bool:
        c0, r0 = grid.world_to_grid(a.x, a.y)
        c1, r1 = grid.world_to_grid(b.x, b.y)
        for col, row in bresenham_line(c0, r0, c1, r1):
            if not grid.is_in_bounds(col, row):
                continue
            if self._cell_blocked(grid, col, row):
                return True
            wx, wy = grid.grid_to_world(col, row)
            if self._circle_blocked(wx, wy, grid):
                return True
        return False

    def check_path(self, path: Sequence[Point2D],
                   grid: OccupancyGrid) -> Optional[int]:
        """Index of the first colliding path point, or None."""
        for i, point in enumerate(path):
            if self._circle_blocked(point.x, point.y, grid):
                return i
        return None

    def distance_to_obstacle(self, x: float, y: float, grid: OccupancyGrid,
                             max_distance: float = 2.0) -> float:
        """Distance from (x, y) to the nearest occupied cell centre.

        Returns ``max_distance`` (saturated) when nothing is nearby.
        """
        reach = int(math.ceil((max_distance + self.footprint.radius)
                              / grid.resolution)) + 1
        col, row = grid.world_to_grid(x, y)
        best = max_distance
        for r in range(max(0, row - reach),
                       min(grid.height, row + reach + 1)):
            for c in range(max(0, col - reach),
                           min(grid.width, col + reach + 1)):
                if not grid.is_occupied(c, r):
                    continue
                wx, wy = grid.grid_to_world(c, r)
                best = min(best, math.hypot(wx - x, wy - y))
        return best

    # ------------------------------------------------------------------ #
    # Tracked-obstacle queries
    # ------------------------------------------------------------------ #
    def circle_hits_track(self, x: float, y: float,
                          tracks: Sequence[TrackedObstacle]) -> bool:
        radius = self.footprint.radius
        for track in tracks:
            if math.hypot(track.position.x - x,
                          track.position.y - y) <= radius + track.radius:
                return True
        return False

    def clearance_to_tracks(self, x: float, y: float,
                            tracks: Sequence[TrackedObstacle]) -> float:
        """Smallest distance to any tracked obstacle surface (can be < 0)."""
        if not tracks:
            return math.inf
        radius = self.footprint.radius
        return min(math.hypot(track.position.x - x, track.position.y - y)
                   - radius - track.radius for track in tracks)

    # ------------------------------------------------------------------ #
    def _circle_blocked(self, x: float, y: float, grid: OccupancyGrid) -> bool:
        """True when any occupied cell intersects the robot's circle."""
        radius = self.footprint.radius
        reach = int(math.ceil(radius / grid.resolution))
        col, row = grid.world_to_grid(x, y)
        for r in range(max(0, row - reach),
                       min(grid.height, row + reach + 1)):
            for c in range(max(0, col - reach),
                           min(grid.width, col + reach + 1)):
                if not self._cell_blocked(grid, c, r):
                    continue
                wx, wy = grid.grid_to_world(c, r)
                if math.hypot(wx - x, wy - y) <= radius:
                    return True
        return False

    def _cell_blocked(self, grid: OccupancyGrid, col: int, row: int) -> bool:
        if grid.is_occupied(col, row):
            return True
        if not self.allow_unknown and grid.is_unknown(col, row):
            return True
        return False


# ---------------------------------------------------------------------- #
# Precomputed safety fields (fast rollout evaluation)
# ---------------------------------------------------------------------- #
def build_safety_fields(grid: OccupancyGrid, robot_radius: float,
                        allow_unknown: bool = False):
    """Precompute per-cell fields for fast trajectory checking.

    Returns ``(blocked, distance_cells)``:

    * ``blocked`` - bool array; True where a robot CIRCLE at the cell
      centre would intersect an obstacle (occupied cells dilated by the
      robot radius).  Unknown cells count as blocked unless
      ``allow_unknown``.  Conservative by up to one cell.
    * ``distance_cells`` - chamfer (approx. Euclidean) distance to the
      nearest occupied cell in CELL units; used for clearance scoring.

    Callers should cache the result keyed on the grid's ``version`` and
    rebuild when the map changes.
    """
    occupied = grid.data >= 100

    # Dilation by the robot radius (exact Euclidean kernel, same as
    # OccupancyGrid.inflate).
    radius_cells = int(math.ceil(robot_radius / grid.resolution))
    blocked = occupied.copy()
    if radius_cells > 0 and np.any(occupied):
        rows, cols = np.nonzero(occupied)
        for r, c in zip(rows, cols):
            r0 = max(0, r - radius_cells)
            r1 = min(grid.height, r + radius_cells + 1)
            c0 = max(0, c - radius_cells)
            c1 = min(grid.width, c + radius_cells + 1)
            d_rows = np.arange(r0, r1)[:, None] - r
            d_cols = np.arange(c0, c1)[None, :] - c
            window = blocked[r0:r1, c0:c1]
            window[np.sqrt(d_rows.astype(float) ** 2
                           + d_cols.astype(float) ** 2)
                   <= radius_cells] = True
    if not allow_unknown:
        blocked = blocked | (grid.data == -1)

    # Chamfer distance transform (1, 1.4 weights - a slight
    # underestimate, which is the safe direction for scoring).
    sqrt2 = 1.4
    dist = np.where(occupied, 0.0, np.inf)
    for r in range(1, grid.height):
        above = dist[r - 1]
        cand = dist[r].copy()
        np.minimum(cand, above + 1.0, out=cand)
        cand[1:] = np.minimum(cand[1:], above[:-1] + sqrt2)
        cand[:-1] = np.minimum(cand[:-1], above[1:] + sqrt2)
        cand[1:] = np.minimum(cand[1:], cand[:-1] + 1.0)  # from the left
        dist[r] = cand
    for r in range(grid.height - 2, -1, -1):
        below = dist[r + 1]
        cand = dist[r].copy()
        np.minimum(cand, below + 1.0, out=cand)
        cand[1:] = np.minimum(cand[1:], below[:-1] + sqrt2)
        cand[:-1] = np.minimum(cand[:-1], below[1:] + sqrt2)
        cand[:-1] = np.minimum(cand[:-1], cand[1:] + 1.0)  # from the right
        dist[r] = cand
    # Unknown cells carry no clearance information.
    dist[grid.data == -1] = 0.0
    return blocked, dist
