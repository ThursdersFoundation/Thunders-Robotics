"""Lidar scan processing: filtering, conversion, segmentation."""
from __future__ import annotations

import numpy as np


def clip_ranges(ranges, min_range=0.05, max_range=10.0):
    """Clip ranges into [min, max], replacing NaN/inf with max_range."""
    ranges = np.asarray(ranges, dtype=float).copy()
    ranges[~np.isfinite(ranges)] = max_range
    return np.clip(ranges, min_range, max_range)


def reject_outliers(ranges, window=5, max_deviation=0.3):
    """Median-filter based outlier rejection on the range array."""
    ranges = np.asarray(ranges, dtype=float)
    half = window // 2
    padded = np.pad(ranges, half, mode="edge")
    medians = np.array([
        np.median(padded[i:i + window]) for i in range(len(ranges))
    ])
    cleaned = ranges.copy()
    bad = np.abs(ranges - medians) > max_deviation
    cleaned[bad] = medians[bad]
    return cleaned


def polar_to_cartesian(ranges, angles):
    """(ranges, angles) -> (n, 2) points in the sensor frame."""
    ranges = np.asarray(ranges, dtype=float).ravel()
    angles = np.asarray(angles, dtype=float).ravel()
    if len(ranges) != len(angles):
        raise ValueError("ranges and angles must have the same length")
    return np.column_stack([ranges * np.cos(angles),
                            ranges * np.sin(angles)])


def segment_scan(ranges, angles, gap_threshold=0.25):
    """Split a scan into point clusters wherever consecutive points jump."""
    pts = polar_to_cartesian(ranges, angles)
    clusters = []
    start = 0
    for i in range(1, len(pts)):
        if np.linalg.norm(pts[i] - pts[i - 1]) > gap_threshold:
            clusters.append(pts[start:i])
            start = i
    clusters.append(pts[start:])
    return [c for c in clusters if len(c) > 0]


def closest_obstacle(ranges, angles):
    """(distance, angle) of the nearest valid return."""
    ranges = clip_ranges(ranges)
    idx = int(np.argmin(ranges))
    return float(ranges[idx]), float(np.asarray(angles)[idx])
