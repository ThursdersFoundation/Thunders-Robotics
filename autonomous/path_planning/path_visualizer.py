"""Path visualization - ASCII and matplotlib rendering.

The matplotlib back-end is imported lazily; the ASCII renderer works
everywhere (and is used by the test suite).

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence

from ..localization.pose_estimator import Point2D, Pose
from ..mapping.occupancy_grid import OccupancyGrid


def render_ascii(grid: OccupancyGrid, path: Sequence[Point2D] = (),
                 robot: Optional[Pose] = None, max_width: int = 60) -> str:
    """Draw a grid with a path ('o') and robot ('@')."""
    path_cells = {grid.world_to_grid(p.x, p.y) for p in path}
    robot_cell = grid.world_to_grid(robot.x, robot.y) if robot else None
    step = max(1, math.ceil(grid.width / max_width))

    lines = []
    for row in range(grid.height - 1, -1, -step):
        chars = []
        for col in range(0, grid.width, step):
            if (col, row) == robot_cell:
                chars.append("@")
            elif (col, row) in path_cells:
                chars.append("o")
            elif grid.is_occupied(col, row):
                chars.append("#")
            elif grid.is_unknown(col, row):
                chars.append("?")
            else:
                chars.append(".")
        lines.append("".join(chars))
    return "\n".join(lines)


def plot(grid: OccupancyGrid, path: Sequence[Point2D] = (),
         robot: Optional[Pose] = None, title: str = "Path",
         show: bool = True):
    """Matplotlib rendering of a grid and path (lazy import)."""
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:  # pragma: no cover - env dependent
        raise ImportError("matplotlib is required for plot(); "
                          "use render_ascii() instead") from exc
    import numpy as np

    fig, ax = plt.subplots(figsize=(7, 7))
    image = grid.to_probability_array()
    image = np.where(np.isnan(image), 0.5, image)
    extent = (grid.origin.x, grid.origin.x + grid.width * grid.resolution,
              grid.origin.y, grid.origin.y + grid.height * grid.resolution)
    ax.imshow(np.flipud(image), cmap="gray_r", vmin=0.0, vmax=1.0,
              extent=extent, origin="lower", alpha=0.9)

    if path:
        ax.plot([p.x for p in path], [p.y for p in path],
                "b.-", linewidth=1.5, markersize=4, label="path")
    if robot:
        ax.plot(robot.x, robot.y, "r^", markersize=12, label="robot")
    ax.set_title(title)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="upper right")
    if show:
        plt.show()
    return fig, ax
