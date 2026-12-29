"""Simulation: global plan + local avoidance stay collision-free."""
import numpy as np

from robotics.navigation.obstacle_avoidance import DynamicWindowApproach
from robotics.navigation.path_planning import GridPlanner


def test_dwa_rollout_from_planned_path_is_safe():
    grid = np.zeros((40, 40))
    grid[18:22, 10:26] = 1          # central wall
    planner = GridPlanner(grid, origin=(-2.0, -2.0), resolution=0.1,
                          inflate_cells=1)
    path = planner.plan((-1.5, 0.0), (1.5, 0.0))
    assert path is not None

    dwa = DynamicWindowApproach(max_speed=0.6, robot_radius=0.15)
    obstacles = [(-0.5, 0.0, 0.25), (0.4, -0.4, 0.2)]
    pose = np.array([path[0][0], path[0][1], 0.0])
    v, w = 0.2, 0.0
    for _ in range(30):
        v, w, traj, _ = dwa.plan(pose, v, w,
                                 (path[-1][0], path[-1][1]), obstacles)
        clearance = dwa._clearance(traj, obstacles)
        assert clearance > dwa.robot_radius     # never collides
        # advance with the chosen constant command
        for _ in range(5):
            pose[0] += v * 0.1 * np.cos(pose[2])
            pose[1] += v * 0.1 * np.sin(pose[2])
            pose[2] += w * 0.1


def test_inflated_plan_keeps_clearance():
    grid = np.zeros((40, 40))
    grid[18:22, 10:26] = 1
    planner = GridPlanner(grid, origin=(-2.0, -2.0), resolution=0.1,
                          inflate_cells=3)
    path = planner.plan((-1.5, 0.0), (1.5, 0.0))
    assert path is not None
    inflated = planner._inflated
    raw = np.where(grid > 0)
    for point in path:
        cell = planner.world_to_cell(point)
        assert inflated[cell] == 0


def test_planner_unreachable_returns_none():
    grid = np.zeros((10, 10))
    grid[:, 5] = 1                   # full wall splits the map
    planner = GridPlanner(grid, origin=(0.0, 0.0), resolution=0.1)
    assert planner.plan((0.05, 0.05), (0.95, 0.95)) is None
