"""Integration: plan a path, time it, follow it with pure pursuit."""
import numpy as np

from robotics.control.trajectory import TrapezoidalProfile
from robotics.navigation.path_planning import GridPlanner
from robotics.navigation.route_management import PurePursuit


def test_plan_to_follow_pipeline():
    grid = np.zeros((30, 40))
    grid[14:16, 8:30] = 1
    planner = GridPlanner(grid, origin=(-2.0, -2.0), resolution=0.1,
                          inflate_cells=1)
    world_path = planner.plan((-1.5, 0.0), (1.5, 0.0))
    assert world_path is not None

    # the planned path must respect the inflated obstacles
    inflated = planner._inflated
    for point in world_path:
        cell = planner.world_to_cell(point)
        assert inflated[cell] == 0

    # trapezoidal timing of the total route
    seg = np.linalg.norm(np.diff(world_path, axis=0), axis=1)
    total = float(seg.sum())
    profile = TrapezoidalProfile(total, v_max=0.8, a_max=0.5)
    assert profile.total_time > 0

    # pure pursuit follows the plan
    path = world_path[::max(1, len(world_path) // 25)]
    follower = PurePursuit(path, lookahead=0.5, goal_tolerance=0.2,
                           nominal_speed=0.4, max_omega=2.0)
    pose = [path[0][0], path[0][1], 0.0]
    done = False
    for _ in range(6000):
        cmd = follower.step(pose)
        if cmd is None:
            done = True
            break
        v, w = cmd
        pose[2] += w * 0.1
        pose[0] += v * 0.1 * np.cos(pose[2])
        pose[1] += v * 0.1 * np.sin(pose[2])
    assert done
    assert np.linalg.norm(np.array(pose[:2]) - path[-1]) <= 0.25
