"""Gain scheduling over operating points with linear interpolation."""
from __future__ import annotations

import numpy as np


class GainScheduler:
    """Maps a scheduling variable to controller gains.

    Gains are interpolated linearly between the registered operating points;
    outside the table the nearest end point's gains are used.
    """

    def __init__(self):
        self._points = []
        self._gains = []

    def add_schedule_point(self, x, gains):
        """Register gains at scheduling value x (any hashable-ordered number)."""
        self._points.append(float(x))
        self._gains.append(np.asarray(gains, dtype=float).ravel().copy())
        order = np.argsort(self._points)
        self._points = [self._points[i] for i in order]
        self._gains = [self._gains[i] for i in order]
        if len(set(self._points)) != len(self._points):
            raise ValueError("duplicate scheduling points")

    def lookup(self, x):
        """Interpolated gains at scheduling value x."""
        if not self._points:
            raise ValueError("no schedule points registered")
        x = float(x)
        pts = np.asarray(self._points)
        gains = np.asarray(self._gains)
        out = np.zeros(gains.shape[1])
        for d in range(gains.shape[1]):
            out[d] = float(np.interp(x, pts, gains[:, d]))
        return out
