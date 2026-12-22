#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Save a map captured with SLAM Toolbox (or slam_toolbox online_async) into
# the maps/ directory: PGM image + YAML metadata, ready for the map_server.
#
# Usage:
#   ros2 run thunders_navigation save_map.py -m my_map
#   ros2 run thunders_navigation save_map.py -m my_map -d ~/maps -r 0.05

"""Save the /map topic (OccupancyGrid) as a PGM + YAML map pair."""

from __future__ import annotations

import argparse
import os
import sys

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node

FREE, OCC, UNKNOWN = 254, 0, 205


class MapSaver(Node):
    def __init__(self, map_name: str, out_dir: str) -> None:
        super().__init__("map_saver")
        self._map_name = map_name
        self._out_dir = out_dir
        self._done = False
        self._sub = self.create_subscription(
            OccupancyGrid, "map", self._on_map, 10)
        self.get_logger().info("waiting for /map ...")

    def _on_map(self, grid: OccupancyGrid) -> None:
        if self._done:
            return
        self._done = True

        width = grid.info.width
        height = grid.info.height
        resolution = grid.info.resolution
        origin = grid.info.origin.position

        # Pack occupancy values into the standard trinary image codes.
        pixels = bytearray(width * height)
        for row in range(height):
            # PGM rows are top-down; the grid rows are bottom-up.
            src = (height - 1 - row) * width
            for col in range(width):
                v = grid.data[src + col]
                if v > 50:
                    pixels[row * width + col] = OCC
                elif v >= 0:
                    pixels[row * width + col] = FREE
                else:
                    pixels[row * width + col] = UNKNOWN

        os.makedirs(self._out_dir, exist_ok=True)
        image_path = os.path.join(self._out_dir, f"{self._map_name}.pgm")
        with open(image_path, "wb") as f:
            f.write(b"P5\n")
            f.write(f"{width} {height}\n".encode("ascii"))
            f.write(b"255\n")
            f.write(bytes(pixels))

        yaml_path = os.path.join(self._out_dir, f"{self._map_name}.yaml")
        with open(yaml_path, "w", encoding="utf-8") as f:
            f.write(f"image: {self._map_name}.pgm\n")
            f.write(f"resolution: {resolution}\n")
            f.write(f"origin: [{origin.x}, {origin.y}, 0.0]\n")
            f.write("negate: 0\n")
            f.write("occupied_thresh: 0.65\n")
            f.write("free_thresh: 0.196\n")

        self.get_logger().info(
            "saved %s (%dx%d @ %.3f m/px)", yaml_path, width, height, resolution)


def main(args=None) -> int:
    parser = argparse.ArgumentParser(description="Save the /map as PGM + YAML")
    parser.add_argument("-m", "--map-name", default="thunders_map")
    parser.add_argument("-d", "--dir", default=None,
                        help="output directory (default: package maps/)")
    ns, ros_args = parser.parse_known_args()

    out_dir = ns.dir
    if out_dir is None:
        from ament_index_python.packages import get_package_share_directory
        out_dir = os.path.join(
            get_package_share_directory("thunders_navigation"), "maps")

    rclpy.init(args=ros_args)
    node = MapSaver(ns.map_name, out_dir)
    try:
        while rclpy.ok() and not node._done:
            rclpy.spin_once(node, timeout_sec=1.0)
        if not node._done:
            print("no /map message received", file=sys.stderr)
            return 1
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
