"""Waypoint list management with progress tracking."""
from __future__ import annotations

import numpy as np


class WaypointManager:
    """Ordered waypoint list with advance/tolerance/loop semantics."""

    def __init__(self, waypoints, loop=False, tolerance=0.15):
        waypoints = np.asarray(waypoints, dtype=float).reshape(-1, 2)
        if len(waypoints) == 0:
            raise ValueError("at least one waypoint is required")
        self.waypoints = waypoints
        self.loop = bool(loop)
        self.tolerance = float(tolerance)
        self._index = 0
        self._finished = False

    @property
    def remaining(self):
        """Number of waypoints not yet reached."""
        return len(self.waypoints) - self._index

    @property
    def finished(self):
        return self._finished

    def current(self):
        """The active waypoint (None when done and not looping)."""
        if self._finished:
            if self.loop:
                self._index = 0
                self._finished = False
            else:
                return None
        if self._index >= len(self.waypoints):
            self._finished = True
            return None
        return self.waypoints[self._index].copy()

    def advance(self):
        """Move to the next waypoint; wraps or finishes depending on mode."""
        if self._index < len(self.waypoints):
            self._index += 1
        if self._index >= len(self.waypoints):
            if self.loop:
                self._index = 0
            else:
                self._finished = True

    def check_reached(self, position):
        """Advance while the position is within tolerance of the waypoint."""
        position = np.asarray(position, dtype=float)
        advanced = False
        while not self._finished:
            wp = self.current()
            if wp is None:
                break
            if np.linalg.norm(wp - position) <= self.tolerance:
                self.advance()
                advanced = True
            else:
                break
        return advanced

    def progress(self):
        """Fraction of waypoints consumed, in [0, 1]."""
        return float(self._index) / len(self.waypoints)

    def remaining_distance(self, position):
        """Straight-line distance through the remaining waypoints."""
        position = np.asarray(position, dtype=float)
        if self._finished:
            return 0.0
        rest = self.waypoints[self._index:]
        pts = np.vstack([position, rest])
        return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
