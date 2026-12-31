"""Map visualization helpers.

Two back-ends:
* ``matplotlib`` for interactive plots (imported lazily so headless
  robots do not pay the cost).
* ASCII rendering that works on any terminal (also used in tests).

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Iterable, Optional, Sequence

import numpy as np

from ..localization.pose_estimator import Pose, Point2D
from .grid_map import GridMap
from .occupancy_grid import OccupancyGrid


def render_ascii(grid: OccupancyGrid, max_width: int = 60,
                 path: Optional[Sequence[Point2D]] = None,
                 robot: Optional[Pose] = None) -> str:
    """Render a grid as text ('#' occupied, '.' free, '?' unknown).

    ``path`` cells are drawn as 'o', the robot cell as '@'.
    """
    if path is not None:
        path_cells = {grid.world_to_grid(p.x, p.y) for p in path}
    else:
        path_cells = set()
    robot_cell = grid.world_to_grid(robot.x, robot.y) if robot else None

    step = max(1, math.ceil(grid.width / max_width))
    lines = []
    for row in range(grid.height - 1, -1, -step):
        chars = []
        for col in range(0, grid.width, step):
            if (col, row) == robot_cell:
                chars.append("@")
                continue
            if (col, row) in path_cells:
                chars.append("o")
                continue
            value = grid.data[row, col]
            if value >= 100:
                chars.append("#")
            elif value == -1:
                chars.append("?")
            else:
                chars.append(".")
        lines.append("".join(chars))
    return "\n".join(lines)


def render_grid_map_ascii(grid_map: GridMap, max_width: int = 60) -> str:
    """ASCII rendering of a log-odds map ('#' likely, ' ' unlikely)."""
    prob = grid_map.probability_array()
    step = max(1, math.ceil(grid_map.width / max_width))
    lines = []
    for row in range(grid_map.height - 1, -1, -step):
        chars = []
        for col in range(0, grid_map.width, step):
            p = prob[row, col]
            if p > 0.65:
                chars.append("#")
            elif p < 0.35:
                chars.append(".")
            else:
                chars.append("?")
        lines.append("".join(chars))
    return "\n".join(lines)


def plot(grid: OccupancyGrid, path: Optional[Sequence[Point2D]] = None,
         robot: Optional[Pose] = None, title: str = "Map",
         show: bool = True):
    """Matplotlib rendering of a grid with optional path and robot marker."""
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:  # pragma: no cover - env dependent
        raise ImportError("matplotlib is required for plot(); "
                          "use render_ascii() instead") from exc

    fig, ax = plt.subplots(figsize=(7, 7))
    prob = grid.to_probability_array()
    image = np.where(np.isnan(prob), 0.5, prob)
    extent = (grid.origin.x, grid.origin.x + grid.width * grid.resolution,
              grid.origin.y, grid.origin.y + grid.height * grid.resolution)
    ax.imshow(np.flipud(image), cmap="RdYlGn_r", vmin=0.0, vmax=1.0,
              extent=extent, origin="lower", alpha=0.85)

    if path:
        xs = [p.x for p in path]
        ys = [p.y for p in path]
        ax.plot(xs, ys, "b.-", linewidth=1.5, markersize=4, label="path")
    if robot:
        ax.plot(robot.x, robot.y, "k^", markersize=12, label="robot")
        ax.arrow(robot.x, robot.y,
                 0.3 * math.cos(robot.theta), 0.3 * math.sin(robot.theta),
                 head_width=0.12, head_length=0.18, fc="k")

    ax.set_title(title)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="upper right")
    if show:
        plt.show()
    return fig, ax
