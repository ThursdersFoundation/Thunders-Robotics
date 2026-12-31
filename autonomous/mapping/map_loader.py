"""Map deserialization - load occupancy grids from disk.

Counterpart to ``map_saver.py``: reads ROS ``map_server`` PGM+YAML
pairs and the lossless ``.npz`` format.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
import os
from typing import Optional, Tuple

import numpy as np

from ..localization.pose_estimator import Pose
from .occupancy_grid import OccupancyGrid, UNKNOWN
from .grid_map import GridMap


def load_map_pgm(yaml_path: str) -> OccupancyGrid:
    """Load a ROS ``map_server`` PGM+YAML pair into an :class:`OccupancyGrid`.

    ``yaml_path`` points at the metadata file; the PGM is resolved
    relative to its directory.  Pixel values: <205 unknown-lean gray is
    treated as unknown (value 205 exactly), >=254 free, <=0 occupied,
    with intermediate values scaled linearly.
    """
    from ..localization.localization_config import load_yaml_dict
    meta = load_yaml_dict(yaml_path)
    if "image" not in meta:
        raise ValueError(f"{yaml_path} is missing the 'image' key")

    base_dir = os.path.dirname(os.path.abspath(yaml_path))
    pgm_path = os.path.join(base_dir, str(meta["image"]))
    pixels = _read_pgm(pgm_path)

    negate = bool(meta.get("negate", 0))
    occupied_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.196))
    resolution = float(meta.get("resolution", 0.05))

    origin = meta.get("origin", [0.0, 0.0, 0.0])
    origin_pose = Pose(float(origin[0]), float(origin[1]),
                       float(origin[2]) if len(origin) > 2 else 0.0)

    height, width = pixels.shape
    data = np.full((height, width), UNKNOWN, dtype=np.int16)
    # Image row 0 is the top of the map -> flip so row 0 is the bottom.
    image = np.flipud(pixels)          # grid orientation
    img = image.astype(float) / 255.0
    if negate:
        img = 1.0 - img
    free_mask = img >= (1.0 - free_thresh)
    occ_mask = img <= (1.0 - occupied_thresh)
    data[free_mask] = 0
    data[occ_mask] = 100
    # Exact 205-gray is the conventional unknown marker.
    data[image == 205] = UNKNOWN

    return OccupancyGrid(resolution, width, height, origin_pose, data)


def load_map_npz(path: str) -> OccupancyGrid:
    """Load the lossless ``.npz`` format written by ``map_saver.py``."""
    with np.load(path) as archive:
        data = archive["data"].astype(np.int16)
        resolution = float(archive["resolution"])
        width = int(archive["width"])
        height = int(archive["height"])
        origin = Pose(float(archive["origin_x"]), float(archive["origin_y"]),
                      float(archive["origin_theta"]))
    return OccupancyGrid(resolution, width, height, origin, data)


def load_grid_map(path: str) -> GridMap:
    """Load either format as a log-odds :class:`GridMap`."""
    if path.endswith(".npz"):
        return GridMap.from_occupancy_grid(load_map_npz(path))
    if path.endswith((".yaml", ".yml")):
        return GridMap.from_occupancy_grid(load_map_pgm(path))
    raise ValueError("unsupported map format: expected .npz or .yaml")


def _read_pgm(path: str) -> np.ndarray:
    """Minimal P5 (binary PGM) reader."""
    with open(path, "rb") as handle:
        header = handle.read(64)
        tokens = []
        offset = 0
        while len(tokens) < 4:
            # skip whitespace/comments
            while offset < len(header) and header[offset:offset + 1].isspace():
                offset += 1
            if header[offset:offset + 1] == b"#":
                offset = header.index(b"\n", offset) + 1
                continue
            start = offset
            while (offset < len(header)
                   and not header[offset:offset + 1].isspace()):
                offset += 1
            tokens.append(header[start:offset])
            if len(tokens) == 1 and tokens[0] != b"P5":
                raise ValueError(f"{path}: only binary P5 PGM files supported")
        magic, w_token, h_token, maxval = tokens
        offset += 1  # single whitespace after maxval
        handle.seek(0)
        handle.read(offset)
        pixels = np.frombuffer(handle.read(), dtype=np.uint8)
    width, height = int(w_token), int(h_token)
    if int(maxval) != 255:
        raise ValueError("only 8-bit PGMs are supported")
    if pixels.size < width * height:
        raise ValueError(f"{path}: truncated PGM payload")
    return pixels[:width * height].reshape((height, width))
