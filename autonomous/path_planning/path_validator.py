"""Path validation - sanity checks before a path is executed.

Verifies that a path stays in bounds, respects a minimum clearance
from obstacles, avoids unknown cells (optionally) and does not exceed a
curvature limit.  Returns a structured :class:`ValidationResult` with
the offending index and reason, so controllers can replan or trim.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional

from ..localization.pose_estimator import Point2D
from ..mapping.occupancy_grid import OccupancyGrid, bresenham_line


@dataclass
class ValidationResult:
    valid: bool
    reasons: List[str] = field(default_factory=list)
    first_invalid_index: Optional[int] = None
    min_clearance: float = math.inf
    max_curvature: float = 0.0


class PathValidator:
    """Checks geometric paths against a map and kinematic limits."""

    def __init__(self, min_clearance: float = 0.15,
                 allow_unknown: bool = False,
                 max_curvature: float = 2.0):
        """
        ``min_clearance``  - required distance (m) to occupied cells.
        ``max_curvature``  - 1/m; 0 disables the curvature check.
        """
        self.min_clearance = min_clearance
        self.allow_unknown = allow_unknown
        self.max_curvature = max_curvature

    # ------------------------------------------------------------------ #
    def validate(self, path: List[Point2D], grid: OccupancyGrid
                 ) -> ValidationResult:
        result = ValidationResult(valid=True)
        if len(path) < 2:
            result.valid = False
            result.reasons.append("path has fewer than 2 points")
            return result

        # 1. Segment safety (occupied / unknown / out-of-bounds cells).
        for i in range(len(path) - 1):
            if not self._segment_safe(path[i], path[i + 1], grid, result):
                result.valid = False
                result.first_invalid_index = result.first_invalid_index or i
                break

        # 2. Clearance at every point.
        for i, point in enumerate(path):
            clearance = self._clearance(grid, point)
            result.min_clearance = min(result.min_clearance, clearance)
            if clearance < self.min_clearance:
                result.valid = False
                result.reasons.append(
                    f"point {i} clearance {clearance:.3f} m < "
                    f"{self.min_clearance:.3f} m")
                if result.first_invalid_index is None:
                    result.first_invalid_index = i
                break

        # 3. Curvature limit (discrete, through 3-point circumcircles).
        if self.max_curvature > 0.0:
            for i in range(1, len(path) - 1):
                curvature = _circumcircle_curvature(path[i - 1], path[i],
                                                    path[i + 1])
                result.max_curvature = max(result.max_curvature, curvature)
                if curvature > self.max_curvature:
                    result.valid = False
                    result.reasons.append(
                        f"curvature {curvature:.2f} 1/m at point {i} "
                        f"exceeds limit {self.max_curvature:.2f}")
                    if result.first_invalid_index is None:
                        result.first_invalid_index = i
                    break

        if result.valid:
            result.reasons.append("ok")
        return result

    # ------------------------------------------------------------------ #
    def _segment_safe(self, a: Point2D, b: Point2D, grid: OccupancyGrid,
                      result: ValidationResult) -> bool:
        c0, r0 = grid.world_to_grid(a.x, a.y)
        c1, r1 = grid.world_to_grid(b.x, b.y)
        for col, row in bresenham_line(c0, r0, c1, r1):
            if not grid.is_in_bounds(col, row):
                result.reasons.append("path leaves map bounds")
                return False
            if grid.is_occupied(col, row):
                result.reasons.append(
                    f"segment enters occupied cell ({col}, {row})")
                return False
            if not self.allow_unknown and grid.is_unknown(col, row):
                result.reasons.append(
                    f"segment enters unknown cell ({col}, {row})")
                return False
        return True

    def _clearance(self, grid: OccupancyGrid, point: Point2D) -> float:
        """Distance from ``point`` to the nearest occupied cell centre."""
        col, row = grid.world_to_grid(point.x, point.y)
        reach = int(math.ceil(self.min_clearance / grid.resolution)) + 2
        best = math.inf
        for r in range(max(0, row - reach),
                       min(grid.height, row + reach + 1)):
            for c in range(max(0, col - reach),
                           min(grid.width, col + reach + 1)):
                if not grid.is_occupied(c, r):
                    continue
                wx, wy = grid.grid_to_world(c, r)
                best = min(best, math.hypot(wx - point.x, wy - point.y))
        return best


def _circumcircle_curvature(a: Point2D, b: Point2D, c: Point2D) -> float:
    """Curvature of the circle through three points (1/radius).

    Collinear points form a straight line: curvature 0 (not infinite).
    """
    ab = math.hypot(b.x - a.x, b.y - a.y)
    bc = math.hypot(c.x - b.x, c.y - b.y)
    ca = math.hypot(a.x - c.x, a.y - c.y)
    if min(ab, bc, ca) < 1e-9:
        return 0.0  # degenerate (duplicate points): no turn
    area = 0.5 * abs((b.x - a.x) * (c.y - a.y)
                     - (c.x - a.x) * (b.y - a.y))
    if area < 1e-9:
        return 0.0  # collinear: straight line
    return 4.0 * area / (ab * bc * ca)
