"""Map serialization - save occupancy grids to disk.

Two formats:
* ROS ``map_server`` style: a binary PGM image plus a YAML metadata
  file (portable, works with Nav2 / ROS tooling).
* NumPy ``.npz``: exact lossless round-trip of the grid array.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import os
from typing import Optional

import numpy as np

from .occupancy_grid import OccupancyGrid, UNKNOWN, FREE, OCCUPIED
from .grid_map import GridMap


def save_map_pgm(grid: OccupancyGrid, base_path: str) -> str:
    """Write ``<base_path>.pgm`` + ``<base_path>.yaml`` (map_server style).

    Returns the metadata YAML path.  Pixel conventions follow ROS:
    occupied -> black (0), free -> white (254), unknown -> gray (205),
    with image row 0 at the top (i.e. max y).
    """
    height, width = grid.height, grid.width
    pixels = np.full((height, width), 205, dtype=np.uint8)
    data = grid.data
    pixels[data == FREE] = 254
    pixels[data >= OCCUPIED] = 0

    pgm_path = base_path if base_path.endswith(".pgm") else base_path + ".pgm"
    yaml_path = os.path.splitext(pgm_path)[0] + ".yaml"

    # Flip vertically so row 0 of the image is the top of the map.
    image = np.flipud(pixels)
    with open(pgm_path, "wb") as handle:
        handle.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        handle.write(image.tobytes())

    with open(yaml_path, "w", encoding="utf-8") as handle:
        handle.write("# Thunders Robotics map metadata (ROS map_server compatible)\n")
        handle.write(f"image: {os.path.basename(pgm_path)}\n")
        handle.write(f"resolution: {grid.resolution}\n")
        handle.write(f"origin: [{grid.origin.x}, {grid.origin.y}, "
                     f"{grid.origin.theta}]\n")
        handle.write("negate: 0\n")
        handle.write("occupied_thresh: 0.65\n")
        handle.write("free_thresh: 0.196\n")
    return yaml_path


def save_map_npz(grid: OccupancyGrid, path: str) -> str:
    """Lossless save of the raw grid array + metadata."""
    npz_path = path if path.endswith(".npz") else path + ".npz"
    np.savez_compressed(
        npz_path,
        data=grid.data,
        resolution=grid.resolution,
        width=grid.width,
        height=grid.height,
        origin_x=grid.origin.x,
        origin_y=grid.origin.y,
        origin_theta=grid.origin.theta,
    )
    return npz_path


def save_grid_map(grid_map: GridMap, base_path: str,
                  free_threshold: float = 0.35,
                  occupied_threshold: float = 0.65) -> str:
    """Save a log-odds :class:`GridMap` as a PGM pair."""
    return save_map_pgm(grid_map.to_occupancy_grid(free_threshold,
                                                   occupied_threshold),
                        base_path)
