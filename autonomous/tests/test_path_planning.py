"""Tests for the path planning subsystem."""
import math
import unittest

from autonomous.localization import Point2D, Pose, Twist
from autonomous.mapping import OccupancyGrid
from autonomous.path_planning import (AStarPlanner, DijkstraPlanner,
                                      GlobalPlanner, GlobalPlannerConfig,
                                      LocalPlanner, LocalPlannerConfig,
                                      PathSmoother, PathValidator,
                                      RRTPlanner, RRTStarPlanner,
                                      TrajectoryOptimizer, path_length,
                                      time_parameterize,
                                      rollout_unicycle,
                                      generate_velocity_samples)


def _free_grid():
    grid = OccupancyGrid(0.1, 100, 100, origin=Pose(-5, -5, 0))
    grid.data[:] = 0
    return grid


def _free_grid():
    """Free 20x20 m map covering [-5, 15] - large enough for every
    test's start/goal coordinates."""
    grid = OccupancyGrid(0.1, 200, 200, origin=Pose(-5, -5, 0))
    grid.data[:] = 0
    return grid


def _wall_grid():
    """Free map with a vertical wall at x ~ 5, gap for y in [4, 5.5]."""
    grid = _free_grid()
    grid.set_world_region(4.9, -5, 5.1, 3.9, 100)
    grid.set_world_region(4.9, 5.6, 5.1, 15, 100)
    return grid


class TestAStar(unittest.TestCase):
    def test_finds_path_around_wall(self):
        grid = _wall_grid()
        result = AStarPlanner().plan(Point2D(1, 1), Point2D(8, 8), grid)
        self.assertTrue(result.success, result.message)
        self.assertEqual(result.planner, "astar")
        # Endpoints match the request.
        self.assertAlmostEqual(result.path[0].x, 1.0)
        self.assertAlmostEqual(result.path[-1].x, 8.0)
        # No waypoint sits inside the wall.
        for p in result.path:
            col, row = grid.world_to_grid(p.x, p.y)
            self.assertFalse(grid.is_occupied(col, row),
                             f"path enters wall at {p}")

    def test_rejects_blocked_goal(self):
        grid = _free_grid()
        grid.set_world_region(7.9, 7.9, 8.1, 8.1, 100)
        result = AStarPlanner().plan(Point2D(0, 0), Point2D(8, 8), grid)
        self.assertFalse(result.success)
        self.assertIn("goal", result.message)

    def test_plans_from_inside_inflated_buffer(self):
        grid = _free_grid()
        grid.set_world_region(0.0, -1.0, 0.2, 1.0, 100)
        inflated = grid.inflate(0.4)
        start = Point2D(-0.3, 0.0)   # free in raw grid, blocked when inflated
        col, row = inflated.world_to_grid(start.x, start.y)
        self.assertTrue(inflated.is_occupied(col, row))
        result = AStarPlanner().plan(start, Point2D(3, 3), inflated)
        self.assertTrue(result.success, result.message)

    def test_start_equals_goal(self):
        grid = _free_grid()
        result = AStarPlanner().plan(Point2D(1, 1), Point2D(1, 1), grid)
        self.assertTrue(result.success)
        self.assertEqual(len(result.path), 2)


class TestDijkstra(unittest.TestCase):
    def test_matches_astar_length(self):
        grid = _wall_grid()
        cfg = GlobalPlannerConfig()
        a = AStarPlanner(cfg).plan(Point2D(1, 1), Point2D(8, 8), grid)
        d = DijkstraPlanner(cfg).plan(Point2D(1, 1), Point2D(8, 8), grid)
        self.assertTrue(a.success and d.success)
        self.assertAlmostEqual(a.length, d.length, delta=1e-6)
        # Dijkstra expands at least as many nodes (no heuristic).
        self.assertGreaterEqual(d.nodes_expanded, a.nodes_expanded)

    def test_optimal_empty_grid_length(self):
        grid = _free_grid()
        result = DijkstraPlanner().plan(Point2D(0, 0), Point2D(2, 2), grid)
        self.assertTrue(result.success)
        # Cell-aligned straight diagonal: ~sqrt(2) per cell step.
        self.assertAlmostEqual(result.length, 2 * math.sqrt(2) * 0.1 * 10,
                               delta=0.35)


class TestRRTFamily(unittest.TestCase):
    def test_rrt_finds_path(self):
        grid = _wall_grid()
        cfg = GlobalPlannerConfig(rrt_seed=42)
        result = RRTPlanner(cfg).plan(Point2D(1, 1), Point2D(8, 8), grid)
        self.assertTrue(result.success, result.message)
        self.assertGreater(len(result.path), 2)

    def test_rrt_star_finds_path(self):
        grid = _wall_grid()
        cfg = GlobalPlannerConfig(rrt_seed=7)
        result = RRTStarPlanner(cfg).plan(Point2D(1, 1), Point2D(8, 8), grid)
        self.assertTrue(result.success, result.message)

    def test_rrt_rejects_blocked_start(self):
        grid = _free_grid()
        grid.set_world_region(0, 0, 0.2, 0.2, 100)
        result = RRTPlanner(GlobalPlannerConfig(rrt_seed=1)).plan(
            Point2D(0.05, 0.05), Point2D(2, 2), grid)
        self.assertFalse(result.success)


class TestGlobalPlanner(unittest.TestCase):
    def test_method_dispatch(self):
        grid = _wall_grid()
        planner = GlobalPlanner(GlobalPlannerConfig(rrt_seed=5))
        for method in ("astar", "dijkstra", "rrt", "rrt_star"):
            result = planner.plan(Point2D(1, 1), Point2D(8, 8), grid,
                                  method=method)
            self.assertTrue(result.success, method)
            self.assertEqual(result.planner, method)

    def test_unknown_method_raises(self):
        planner = GlobalPlanner()
        with self.assertRaises(ValueError):
            planner.plan(Point2D(0, 0), Point2D(1, 1), _free_grid(),
                         method="magic")

    def test_smoothing_never_lengthens_much(self):
        grid = _free_grid()
        planner = GlobalPlanner(GlobalPlannerConfig(method="astar"))
        result = planner.plan(Point2D(-4, -4), Point2D(4, 4), grid)
        self.assertTrue(result.success)
        raw = DijkstraPlanner().plan(Point2D(-4, -4), Point2D(4, 4), grid)
        self.assertLessEqual(result.length, raw.length * 1.05)


class TestSmoothingAndValidation(unittest.TestCase):
    def test_shortcut_reduces_points(self):
        grid = _free_grid()
        path = [Point2D(0, 0), Point2D(1, 0), Point2D(2, 0), Point2D(3, 0)]
        smoother = PathSmoother()
        short = smoother.shortcut(path, grid)
        self.assertLess(len(short), len(path))
        self.assertAlmostEqual(short[0].x, 0.0)
        self.assertAlmostEqual(short[-1].x, 3.0)

    def test_gradient_smooth_keeps_endpoints(self):
        path = [Point2D(0, 0), Point2D(1, 0.5), Point2D(2, 0)]
        smoother = PathSmoother()
        smoothed = smoother.smooth(path, None, max_iterations=50)
        self.assertAlmostEqual(smoothed[0].x, 0.0)
        self.assertAlmostEqual(smoothed[-1].x, 2.0)
        self.assertLess(path_length(smoothed), path_length(path) + 0.1)

    def test_validator_flags_blocked_path(self):
        grid = _free_grid()
        grid.set_world_region(0.9, -0.5, 1.1, 0.5, 100)
        validator = PathValidator(min_clearance=0.05)
        bad = [Point2D(0, 0), Point2D(2, 0)]
        self.assertFalse(validator.validate(bad, grid).valid)
        good = [Point2D(0, 1), Point2D(2, 1)]
        result = validator.validate(good, grid)
        self.assertTrue(result.valid, result.reasons)

    def test_validator_clearance_report(self):
        grid = _free_grid()
        grid.set_world_region(0.9, -0.5, 1.1, 0.2, 100)
        validator = PathValidator(min_clearance=0.05)
        result = validator.validate([Point2D(0, 0.4), Point2D(1.0, 0.4),
                                     Point2D(2, 0.4)], grid)
        self.assertTrue(result.valid, result.reasons)
        self.assertGreater(result.min_clearance, 0.05)
        self.assertLess(result.min_clearance, 0.5)


class TestTrajectories(unittest.TestCase):
    def test_rollout_straight_and_arc(self):
        straight = rollout_unicycle(Pose(0, 0, 0), 1.0, 0.0, 0.1, 10)
        self.assertAlmostEqual(straight[-1].x, 1.0, delta=1e-9)
        arc = rollout_unicycle(Pose(0, 0, 0), math.pi / 2, math.pi / 2,
                               1.0, 1)
        # Quarter circle of radius v/w = 1: ends at (1, 1) heading pi/2.
        self.assertAlmostEqual(arc[-1].x, 1.0, delta=1e-9)
        self.assertAlmostEqual(arc[-1].y, 1.0, delta=1e-9)
        self.assertAlmostEqual(arc[-1].theta, math.pi / 2, delta=1e-9)

    def test_velocity_samples(self):
        samples = generate_velocity_samples(Twist(), (0, 1), (-1, 1), 3, 3)
        self.assertEqual(len(samples), 9)
        self.assertTrue(all(s.linear >= 0 for s in samples))

    def test_time_parameterization(self):
        path = [Point2D(0, 0), Point2D(1, 0), Point2D(2, 0)]
        traj = time_parameterize(path, v_max=1.0, a_max=0.5, dt=0.1)
        self.assertGreater(len(traj), 5)
        # Time is monotonically increasing.
        times = [p.time for p in traj]
        self.assertEqual(times, sorted(times))
        # Starts and ends at rest.
        self.assertAlmostEqual(traj[0].speed, 0.0, delta=0.05)
        self.assertAlmostEqual(traj[-1].speed, 0.0, delta=0.05)
        # Final point is the path end.
        self.assertAlmostEqual(traj[-1].pose.x, 2.0, delta=1e-6)

    def test_optimizer_pushes_away_from_obstacle(self):
        grid = _free_grid()
        grid.set_world_region(0.4, -0.2, 0.6, 0.2, 100)
        path = [Point2D(0, 0), Point2D(0.5, 0.0), Point2D(1.0, 0.0)]
        checker = PathValidator(min_clearance=0.01)
        before = checker.validate(path, grid).min_clearance
        optimizer = TrajectoryOptimizer()
        optimized = optimizer.optimize(path, grid)
        after = checker.validate(optimized, grid).min_clearance
        self.assertGreater(after, before)


class TestLocalPlanner(unittest.TestCase):
    def test_drives_toward_path_end(self):
        grid = _free_grid()
        planner = LocalPlanner(LocalPlannerConfig(robot_radius=0.2))
        path = [Point2D(-2, -2), Point2D(2, 2)]
        cmd, done = planner.compute_velocity_command(Pose(-2, -2, 0),
                                                     Twist(), path, grid)
        self.assertFalse(done)
        self.assertGreater(cmd.linear, 0.0)
        self.assertAlmostEqual(planner.last_command.linear, cmd.linear)

    def test_flags_goal_reached(self):
        grid = _free_grid()
        planner = LocalPlanner(LocalPlannerConfig(robot_radius=0.2))
        path = [Point2D(0, 0), Point2D(2, 0)]
        _, done = planner.compute_velocity_command(Pose(2.0, 0.0, 0),
                                                   Twist(), path, grid)
        self.assertTrue(done)

    def test_empty_path_is_done(self):
        planner = LocalPlanner()
        cmd, done = planner.compute_velocity_command(Pose(), Twist(), [],
                                                     None)
        self.assertTrue(done)
        self.assertEqual((cmd.linear, cmd.angular), (0.0, 0.0))


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
