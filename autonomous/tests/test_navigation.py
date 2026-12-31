"""Tests for the navigation subsystem."""
import math
import unittest

from autonomous.localization import Point2D, Pose, Twist
from autonomous.mapping import OccupancyGrid
from autonomous.obstacle_avoidance import TrackedObstacle
from autonomous.navigation import (ControlCommand, NavigationManager,
                                   NavigationConfig, NavigationState,
                                   NavigationStateMachine, InvalidTransition,
                                   PurePursuitController, Route, RouteManager,
                                   Waypoint, WaypointManager)
from autonomous.navigation import navigation_utils as nav_utils


def _step_unicycle(pose: Pose, v: float, w: float, dt: float) -> Pose:
    """Exact unicycle integration used by the closed-loop tests."""
    if abs(w) < 1e-9:
        return Pose(pose.x + v * dt * math.cos(pose.theta),
                    pose.y + v * dt * math.sin(pose.theta), pose.theta)
    return Pose(pose.x + (v / w) * (math.sin(pose.theta + w * dt)
                                    - math.sin(pose.theta)),
                pose.y - (v / w) * (math.cos(pose.theta + w * dt)
                                    - math.cos(pose.theta)),
                (pose.theta + w * dt + math.pi) % (2 * math.pi) - math.pi)


def _simulate(nav, start, dt=0.1, max_steps=4000, tracks_fn=None, grid=None):
    """Closed-loop simulation with perfect velocity feedback."""
    pose, twist, seen = start, Twist(), set()
    min_clear = math.inf
    for step in range(max_steps):
        tracks = tracks_fn(step, pose) if tracks_fn else None
        cmd = nav.update(pose, twist, tracks=tracks, dt=dt)
        seen.add(nav.machine.state)
        twist = Twist(cmd.linear, cmd.angular)
        pose = _step_unicycle(pose, cmd.linear, cmd.angular, dt)
        if tracks:
            for t in tracks:
                min_clear = min(min_clear, math.hypot(
                    t.position.x - pose.x, t.position.y - pose.y) - t.radius)
        if cmd.done:
            break
        if grid is not None and grid.is_occupied(
                *grid.world_to_grid(pose.x, pose.y)):
            return step, pose, seen, -math.inf, False
    return step, pose, seen, min_clear, True


class TestStateMachine(unittest.TestCase):
    def test_legal_lifecycle(self):
        sm = NavigationStateMachine()
        sm.transition_to(NavigationState.PLANNING)
        sm.transition_to(NavigationState.FOLLOWING)
        sm.transition_to(NavigationState.GOAL_REACHED)
        sm.transition_to(NavigationState.IDLE)
        self.assertEqual(sm.transition_count, 4)

    def test_illegal_transition_raises(self):
        sm = NavigationStateMachine(NavigationState.IDLE)
        with self.assertRaises(InvalidTransition):
            sm.transition_to(NavigationState.FOLLOWING)

    def test_self_loop_allowed_and_predicates(self):
        sm = NavigationStateMachine(NavigationState.FOLLOWING)
        sm.transition_to(NavigationState.FOLLOWING)  # no-op
        self.assertTrue(sm.is_active)
        self.assertFalse(sm.is_mission_complete)
        sm.transition_to(NavigationState.GOAL_REACHED)
        self.assertTrue(sm.is_mission_complete)

    def test_try_transition(self):
        sm = NavigationStateMachine(NavigationState.IDLE)
        self.assertFalse(sm.try_transition(NavigationState.FOLLOWING))
        self.assertTrue(sm.try_transition(NavigationState.PLANNING))


class TestWaypointManager(unittest.TestCase):
    def test_reach_and_advance(self):
        wm = WaypointManager()
        wm.add(Waypoint.at(1, 0))
        wm.add(Waypoint.at(2, 0))
        events = wm.update(Pose(1.0, 0.0, 0.0))
        self.assertEqual(len(events), 1)
        self.assertEqual(wm.current.position.x, 2.0)
        self.assertFalse(wm.reached_all)

    def test_reached_all_and_progress(self):
        wm = WaypointManager()
        for x in (1, 2, 3):
            wm.add(Waypoint.at(x, 0))
        self.assertEqual(wm.progress, 0.0)
        for x in (1, 2, 3):   # visit them in order
            wm.update(Pose(float(x), 0.0, 0.0))
        self.assertTrue(wm.reached_all)
        self.assertEqual(wm.progress, 1.0)

    def test_yaw_requirement_blocks(self):
        wm = WaypointManager()
        wm.add(Waypoint.at(0, 0, yaw=1.0))
        self.assertEqual(wm.update(Pose(0, 0, 0.0)), [])  # wrong heading
        self.assertEqual(len(wm.update(Pose(0, 0, 1.0))), 1)

    def test_loop(self):
        wm = WaypointManager(loop=True)
        wm.add(Waypoint.at(1, 0))
        # Finishing a pass immediately starts the next, so reached_all
        # (mission over) is never True while looping.
        wm.update(Pose(1.0, 0.0, 0.0))
        self.assertEqual(wm.completed_passes, 1)
        self.assertFalse(wm.reached_all)
        self.assertIsNotNone(wm.current)      # already on pass 2
        wm.update(Pose(1.0, 0.0, 0.0))        # still there: pass 2 done
        self.assertEqual(wm.completed_passes, 2)
        self.assertFalse(wm.reached_all)

    def test_skip_and_remove(self):
        wm = WaypointManager()
        wm.add(Waypoint.at(1, 0))
        wm.add(Waypoint.at(2, 0))
        wm.skip()
        self.assertEqual(wm.current_index, 1)
        wm.remove(0)
        self.assertEqual(wm.current_index, 0)


class TestNavigationUtils(unittest.TestCase):
    def test_angle_helpers(self):
        self.assertAlmostEqual(abs(nav_utils.normalize_angle(3 * math.pi)),
                               math.pi, delta=1e-9)
        self.assertAlmostEqual(nav_utils.angle_difference(0.1, -0.1),
                               0.2, delta=1e-9)

    def test_closest_point_on_path(self):
        path = [Point2D(0, 0), Point2D(1, 0), Point2D(1, 1)]
        idx, point, dist = nav_utils.closest_point_on_path(path, Pose(0.5, 0.2, 0))
        self.assertEqual(idx, 0)
        self.assertAlmostEqual(point.x, 0.5, delta=1e-9)
        self.assertAlmostEqual(dist, 0.2, delta=1e-9)

    def test_lookahead_point(self):
        path = [Point2D(0, 0), Point2D(1, 0), Point2D(2, 0)]
        target = nav_utils.lookahead_point(path, Pose(0.2, 0, 0), 0.6)
        self.assertAlmostEqual(target.x, 0.8, delta=1e-9)
        # Beyond the end -> path end.
        target = nav_utils.lookahead_point(path, Pose(1.9, 0, 0), 5.0)
        self.assertEqual(target.x, 2.0)

    def test_path_length_and_bounds(self):
        path = [Point2D(0, 0), Point2D(3, 4)]
        self.assertAlmostEqual(nav_utils.path_length(path), 5.0)
        self.assertEqual(nav_utils.path_bounds(path), (0, 0, 3, 4))


class TestPurePursuitController(unittest.TestCase):
    def test_converges_on_straight_path(self):
        controller = PurePursuitController()
        pose = Pose(0, 0.5, 0)
        path = [Point2D(0, 0), Point2D(5, 0), Point2D(10, 0)]
        for _ in range(120):
            cmd = controller.compute_command(pose, Twist(0, 0), path)
            pose = _step_unicycle(pose, cmd.linear, cmd.angular, 0.1)
            if cmd.done:
                break
        self.assertLess(abs(pose.y), 0.15)
        self.assertGreater(pose.x, 8.0)

    def test_rotates_when_target_behind(self):
        controller = PurePursuitController()
        cmd = controller.compute_command(Pose(0, 0, math.pi), Twist(0, 0),
                                         [Point2D(0, 0), Point2D(3, 0)])
        self.assertEqual(cmd.linear, 0.0)
        self.assertNotEqual(cmd.angular, 0.0)
        self.assertEqual(cmd.reason, "rotating to path")

    def test_goal_yaw_alignment(self):
        controller = PurePursuitController()
        controller.set_goal_yaw(math.pi / 2)
        cmd = controller.compute_command(Pose(3, 0, 0), Twist(0, 0),
                                         [Point2D(0, 0), Point2D(3, 0)])
        self.assertEqual(cmd.linear, 0.0)
        self.assertGreater(cmd.angular, 0.0)  # turning toward +pi/2
        cmd = controller.compute_command(Pose(3, 0, math.pi / 2), Twist(0, 0),
                                         [Point2D(0, 0), Point2D(3, 0)])
        self.assertTrue(cmd.done)


class TestRouteManager(unittest.TestCase):
    def test_route_lifecycle(self):
        rm = RouteManager()
        rm.add_route("patrol", [Waypoint.at(0, 0), Waypoint.at(2, 0)])
        self.assertTrue(rm.start_route("patrol"))
        self.assertFalse(rm.start_route("missing"))
        self.assertEqual(rm.current_waypoint.position.x, 0.0)
        rm.update(Pose(0, 0, 0))
        self.assertEqual(rm.current_waypoint.position.x, 2.0)
        rm.update(Pose(2, 0, 0))
        self.assertTrue(rm.finished)

    def test_dict_roundtrip(self):
        rm = RouteManager()
        rm.add_route("loop", [Waypoint.at(1, 1), Waypoint.at(2, 2)], loop=True)
        restored = RouteManager.from_dict(rm.to_dict())
        self.assertTrue(restored.has_route("loop"))
        self.assertTrue(restored.get_route("loop").loop)
        self.assertEqual(len(restored.get_route("loop").waypoints), 2)


class TestNavigationManager(unittest.TestCase):
    @staticmethod
    def _free_grid():
        grid = OccupancyGrid(0.1, 100, 100, origin=Pose(-5, -5, 0))
        grid.data[:] = 0
        return grid

    @staticmethod
    def _wall_grid():
        grid = OccupancyGrid(0.1, 100, 100, origin=Pose(-5, -5, 0))
        grid.data[:] = 0
        # Vertical wall with a gap above y ~ 2 m.
        grid.set_world_region(1.9, -5, 2.1, 2.0, 100)
        return grid

    def test_reaches_goal_around_wall(self):
        grid = self._wall_grid()
        nav = NavigationManager(NavigationConfig())
        nav.set_map(grid)
        nav.go_to(4.0, 4.0)
        steps, pose, seen, _, intact = _simulate(nav, Pose(-4, -4, 0),
                                                 grid=grid)
        self.assertTrue(intact, "robot collided with the wall")
        self.assertIs(nav.machine.state, NavigationState.GOAL_REACHED)
        self.assertLess(math.hypot(pose.x - 4, pose.y - 4), 0.25)

    def test_waypoint_mission(self):
        grid = self._free_grid()
        nav = NavigationManager(NavigationConfig())
        nav.set_map(grid)
        nav.follow_waypoints([Waypoint.at(-3, 3), Waypoint.at(3, 3),
                              Waypoint.at(3, -3)])
        steps, pose, seen, _, intact = _simulate(nav, Pose(-3, -3, 0),
                                                 grid=grid, max_steps=6000)
        self.assertTrue(intact)
        self.assertIs(nav.machine.state, NavigationState.GOAL_REACHED)
        self.assertLess(math.hypot(pose.x - 3, pose.y + 3), 0.25)

    def test_avoids_dynamic_crossing_obstacle(self):
        grid = self._free_grid()
        nav = NavigationManager(NavigationConfig())
        nav.set_map(grid)
        nav.go_to(4.5, 0)

        def crosser(step, pose):
            t = step * 0.1
            if t > 30:
                return None
            return [TrackedObstacle(
                1, Point2D(0.5, -2.5 + 0.35 * t), Point2D(0.0, 0.35),
                0.25, 10, 0)]

        steps, pose, seen, clearance, intact = _simulate(
            nav, Pose(-4.5, 0, 0), tracks_fn=crosser, grid=grid,
            max_steps=6000)
        self.assertTrue(intact)
        self.assertIs(nav.machine.state, NavigationState.GOAL_REACHED)
        self.assertGreater(clearance, -0.1)  # never rammed the obstacle

    def test_routes_around_static_blocker(self):
        grid = self._free_grid()
        nav = NavigationManager(NavigationConfig())
        nav.set_map(grid)
        nav.go_to(4.5, 0)

        def blocker(step, pose):
            return [TrackedObstacle(1, Point2D(0, 0), Point2D(0, 0),
                                    0.25, 10, 0)]

        steps, pose, seen, clearance, intact = _simulate(
            nav, Pose(-4.5, 0, 0), tracks_fn=blocker, grid=grid,
            max_steps=4000)
        self.assertTrue(intact)
        self.assertIs(nav.machine.state, NavigationState.GOAL_REACHED,
                      msg=str(nav.status()))
        self.assertGreater(clearance, 0.0, "touched the obstacle")

    def test_error_on_unreachable_goal(self):
        grid = self._free_grid()
        grid.set_world_region(-5, -5, 5, 5, 100)  # seal the whole map
        nav = NavigationManager(NavigationConfig())
        nav.set_map(grid)
        nav.go_to(4.0, 4.0)
        cmd = nav.update(Pose(-4, -4, 0), Twist(), dt=0.1)
        self.assertIs(nav.machine.state, NavigationState.ERROR)
        self.assertIn("planning failed", cmd.reason)

    def test_cancel_and_status(self):
        nav = NavigationManager(NavigationConfig())
        nav.go_to(1, 1)
        cmd = nav.update(Pose(0, 0, 0), Twist(), dt=0.1)
        nav.cancel()
        self.assertIs(nav.machine.state, NavigationState.IDLE)
        status = nav.status()
        self.assertEqual(status["state"], "IDLE")
        self.assertIn("stats", status)


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
