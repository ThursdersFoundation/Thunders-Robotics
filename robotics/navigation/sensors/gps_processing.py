"""GPS processing: local flat-earth projection, outlier filter, smoothing."""
from __future__ import annotations

import numpy as np

EARTH_RADIUS_M = 6371000.0


def haversine_m(lat1, lon1, lat2, lon2):
    """Great-circle distance in metres between two WGS84 points."""
    phi1, phi2 = np.radians([lat1, lat2])
    dphi = np.radians(lat2 - lat1)
    dlam = np.radians(lon2 - lon1)
    a = np.sin(dphi / 2) ** 2 + np.cos(phi1) * np.cos(phi2) * np.sin(dlam / 2) ** 2
    return float(2 * EARTH_RADIUS_M * np.arcsin(np.sqrt(a)))


def lla_to_enu(lat, lon, lat0, lon0, alt=0.0, alt0=0.0):
    """Small-angle local projection: (east, north, up) metres about (lat0, lon0)."""
    east = np.radians(lon - lon0) * EARTH_RADIUS_M * np.cos(np.radians(lat0))
    north = np.radians(lat - lat0) * EARTH_RADIUS_M
    up = float(alt - alt0)
    return float(east), float(north), up


def enu_to_lla(east, north, lat0, lon0):
    """Inverse of :func:`lla_to_enu` (altitude not recovered)."""
    lat = lat0 + np.degrees(north / EARTH_RADIUS_M)
    lon = lon0 + np.degrees(east / (EARTH_RADIUS_M * np.cos(np.radians(lat0))))
    return float(lat), float(lon)


class GPSFixFilter:
    """Rejects position jumps larger than ``max_jump`` and smooths the rest."""

    def __init__(self, max_jump=5.0, smooth_window=5):
        self.max_jump = float(max_jump)
        self.smooth_window = int(smooth_window)
        self._accepted = []
        self._last = None
        self.n_rejected = 0

    def update(self, east, north):
        """Feed one (e, n) fix; returns the filtered (e, n) or None."""
        fix = np.array([float(east), float(north)])
        if self._last is not None and np.linalg.norm(fix - self._last) > self.max_jump:
            self.n_rejected += 1
            return None
        self._accepted.append(fix)
        self._last = fix
        window = self._accepted[-self.smooth_window:]
        mean = np.mean(window, axis=0)
        return (float(mean[0]), float(mean[1]))
