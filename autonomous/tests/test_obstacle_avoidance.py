"""Tests for the obstacle avoidance subsystem."""
import math
import unittest

import numpy as np

from autonomous.localization import Point2D, Pose, Twist
from autonomous.mapping import OccupancyGrid
from autonomous.obstacle_avoidance import (AvoidanceController, Detection,
                                           DynamicWindowApproach,
                                           EmergencyStop, Footprint,
                                           MotionKind, ObstacleClassifier,
                                           ObstacleConfig, ObstacleDetector,
                                           ObstacleTracker,
                                           PotentialField,
                                           PotentialFieldConfig, SizeClass,
                                           TrackedObstacle,
                                           VelocityObstacle,
                                           time_to_collision,
                                           CollisionChecker,
                                           CollisionPrediction)
from autonomous.obstacle_avoidance.collision_checker import \
    build_safety_fields
from autonomous.path_planning import LocalPlannerConfig


def _free_grid(resolution=0.1, size=60):
    grid = OccupancyGrid(resolution, size, size,
                         origin=Pose(-size / 2 * resolution,
                                     -size / 2 * resolution, 0))
    grid.data[:] = 0
    return grid


class TestDetector(unittest.TestCase):
    @staticmethod
    def _scan():
        angles = np.linspace(-math.pi / 2, math.pi / 2, 181)
        ranges = np.full_like(angles, 10.0)   # beyond max range
        ranges[40:60] = 2.0                   # block at ~ -40 deg
        ranges[120:140] = 4.0                 # block at ~ +30 deg
        return ranges, angles

    def test_clusters_two_objects(self):
        ranges, angles = self._scan()
        detections = ObstacleDetector().detect(ranges, angles,
                                               pose=Pose(0, 0, 0))
        self.assertEqual(len(detections), 2)
        for d in detections:
            self.assertGreaterEqual(d.num_points, 2)
            self.assertGreater(d.radius, 0.0)

    def test_rejects_invalid_and_far(self):
        angles = np.linspace(-1, 1, 50)
        # Everything beyond max range except two beams -> below
        # min_cluster_size.
        ranges = np.where(np.abs(angles) < 0.05, 1.0, 10.0)
        detections = ObstacleDetector(
            ObstacleConfig(min_cluster_size=3)).detect(ranges, angles)
        self.assertEqual(len(detections), 0)

    def test_shape_mismatch_raises(self):
        with self.assertRaises(ValueError):
            ObstacleDetector().detect(np.zeros(10), np.zeros(5))


class TestTracker(unittest.TestCase):
    def test_velocity_estimate(self):
        tracker = ObstacleTracker()
        tracks = []
        for k in range(6):
            detection = [Detection(centroid=Point2D(1.0 + 0.05 * k, 2.0),
                                   radius=0.2, num_points=10,
                                   mean_range=2.2)]
            tracks = tracker.update(detection, dt=0.1)
        self.assertEqual(len(tracks), 1)
        self.assertAlmostEqual(tracks[0].speed, 0.5, delta=0.15)
        self.assertGreater(tracks[0].velocity.x, 0.1)

    def test_gating_separates_objects(self):
        tracker = ObstacleTracker()
        two = [Detection(centroid=Point2D(0, 0), radius=0.1,
                         num_points=5, mean_range=1),
               Detection(centroid=Point2D(3, 3), radius=0.1,
                         num_points=5, mean_range=4)]
        tracks = tracker.update(two, dt=0.1)
        self.assertEqual(len(tracks), 2)
        # Move only the first; the second must stay where it was.
        one = [Detection(centroid=Point2D(0.1, 0), radius=0.1,
                         num_points=5, mean_range=1)]
        tracks = tracker.update(one, dt=0.1)
        self.assertEqual(len(tracks), 2)

    def test_prunes_stale_tracks(self):
        tracker = ObstacleTracker(ObstacleConfig(max_missed_updates=2))
        seed = [Detection(centroid=Point2D(0, 0), radius=0.1,
                          num_points=5, mean_range=1)]
        tracker.update(seed, dt=0.1)
        for _ in range(4):
            tracker.update([], dt=0.1)
        self.assertEqual(tracker.num_tracks, 0)

    def test_dynamic_filter(self):
        track = TrackedObstacle(1, Point2D(0, 0), Point2D(0.5, 0), 0.2, 5, 0)
        tracker = ObstacleTracker()
        self.assertTrue(tracker.get_dynamic_tracks([track]))
        still = TrackedObstacle(2, Point2D(0, 0), Point2D(0, 0), 0.2, 5, 0)
        self.assertFalse(tracker.get_dynamic_tracks([still]))


class TestClassifier(unittest.TestCase):
    def test_dynamic_classification(self):
        classifier = ObstacleClassifier()
        track = TrackedObstacle(1, Point2D(0, 0), Point2D(1.0, 0), 0.3, 5, 0)
        result = classifier.classify(track)
        self.assertIs(result.motion, MotionKind.DYNAMIC)
        self.assertTrue(result.is_dynamic)

    def test_static_requires_persistence(self):
        classifier = ObstacleClassifier()
        track = TrackedObstacle(1, Point2D(0, 0), Point2D(0.0, 0), 0.3, 1, 0)
        first = classifier.classify(track)
        self.assertIs(first.motion, MotionKind.UNKNOWN)
        track.age = 5
        later = classifier.classify(track)
        self.assertIs(later.motion, MotionKind.STATIC)
        self.assertGreater(later.confidence, first.confidence)

    def test_size_buckets(self):
        classifier = ObstacleClassifier()
        small = TrackedObstacle(1, Point2D(0, 0), Point2D(0, 0), 0.10, 5, 0)
        medium = TrackedObstacle(2, Point2D(0, 0), Point2D(0, 0), 0.30, 5, 0)
        large = TrackedObstacle(3, Point2D(0, 0), Point2D(0, 0), 0.90, 5, 0)
        classes = classifier.classify_all([small, medium, large])
        self.assertIs(classes[1].size, SizeClass.SMALL)
        self.assertIs(classes[2].size, SizeClass.MEDIUM)
        self.assertIs(classes[3].size, SizeClass.LARGE)
        classifier.forget(1)
        classifier.reset()


class TestCollisionChecker(unittest.TestCase):
    def test_pose_collision(self):
        grid = _free_grid(0.1, 50)
        grid.set_world_region(1.4, -0.2, 1.6, 0.2, 100)
        checker = CollisionChecker(Footprint.circular(0.2))
        self.assertFalse(checker.is_pose_colliding(Pose(0, 0, 0), grid))
        self.assertTrue(checker.is_pose_colliding(Pose(1.5, 0, 0), grid))
        # Circle radius reaches the wall from 1.3 m away.
        self.assertTrue(checker.is_pose_colliding(Pose(1.3, 0, 0), grid))

    def test_distance_to_obstacle(self):
        grid = _free_grid(0.1, 50)
        grid.set_world_region(1.4, -0.2, 1.6, 0.2, 100)
        checker = CollisionChecker(Footprint.circular(0.2))
        distance = checker.distance_to_obstacle(0, 0, grid, max_distance=2.0)
        self.assertGreater(distance, 1.0)
        self.assertLess(distance, 1.6)

    def test_path_and_segment_checks(self):
        grid = _free_grid(0.1, 50)
        grid.set_world_region(0.9, -0.5, 1.1, 0.5, 100)
        checker = CollisionChecker(Footprint.circular(0.1))
        path = [Point2D(0, 0), Point2D(0.8, 0), Point2D(1.05, 0)]
        self.assertEqual(checker.check_path(path, grid), 2)
        self.assertTrue(checker.is_segment_colliding(
            Point2D(0, 0), Point2D(2, 0), grid))
        self.assertFalse(checker.is_segment_colliding(
            Point2D(0, 1), Point2D(2, 1), grid))

    def test_track_clearance(self):
        checker = CollisionChecker(Footprint.circular(0.2))
        track = TrackedObstacle(1, Point2D(1, 0), Point2D(0, 0), 0.2, 1, 0)
        self.assertFalse(checker.circle_hits_track(0, 0, [track]))
        self.assertTrue(checker.circle_hits_track(0.7, 0, [track]))
        self.assertAlmostEqual(checker.clearance_to_tracks(0, 0, [track]),
                               0.6, delta=1e-9)


class TestCollisionPrediction(unittest.TestCase):
    def test_ttc_head_on(self):
        t = time_to_collision(0, 0, 1, 0, 5, 0, -1, 0,
                              combined_radius=0.4, max_time=10)
        self.assertAlmostEqual(t, 2.3, delta=1e-9)

    def test_ttc_no_relative_motion_or_miss(self):
        self.assertIsNone(time_to_collision(0, 0, 0, 0, 5, 0, 0, 0, 0.4))
        self.assertAlmostEqual(time_to_collision(0, 0, 0, 0, 0.2, 0, 0, 0,
                                                 0.4), 0.0)
        # Passing trajectories never touch.
        self.assertIsNone(time_to_collision(0, -1, 1, 0, 5, 1, 0, 0, 0.4))

    def test_predicts_risk_on_collision_course(self):
        prediction = CollisionPrediction(robot_radius=0.2, horizon=3.0)
        track = TrackedObstacle(1, Point2D(1.0, 0.0), Point2D(0.0, 0.0),
                                0.25, 10, 0)
        risks = prediction.predict_with_command(Pose(0, 0, 0),
                                                Twist(0.5, 0.0), [track])
        self.assertGreaterEqual(len(risks), 1)
        self.assertEqual(risks[0].track_id, 1)
        self.assertLessEqual(risks[0].time, 3.0)

    def test_no_risk_when_paths_diverge(self):
        prediction = CollisionPrediction(robot_radius=0.2, horizon=3.0)
        track = TrackedObstacle(1, Point2D(1.0, 3.0), Point2D(0.0, 0.0),
                                0.25, 10, 0)
        risks = prediction.predict_with_command(Pose(0, 0, 0),
                                                Twist(0.5, 0.0), [track])
        self.assertEqual(len(risks), 0)

    def test_time_to_first_collision(self):
        prediction = CollisionPrediction(robot_radius=0.2)
        head_on = TrackedObstacle(1, Point2D(2, 0), Point2D(-0.5, 0),
                                  0.25, 5, 0)
        t = prediction.time_to_first_collision(Pose(), Twist(0.5, 0),
                                               [head_on])
        self.assertIsNotNone(t)
        self.assertLess(t, 3.0)


class TestDWA(unittest.TestCase):
    def test_drives_straight_on_clear_grid(self):
        grid = _free_grid()
        dwa = DynamicWindowApproach(LocalPlannerConfig(robot_radius=0.2,
                                                       dt=0.1))
        result = dwa.compute(Pose(0, 0, 0), Twist(0.4, 0),
                             Point2D(2.5, 0), grid)
        self.assertTrue(result.feasible)
        self.assertGreater(result.linear, 0.0)
        self.assertLess(abs(result.angular), 0.1)
        self.assertEqual(len(result.trajectory) > 1, True)

    def test_wall_forces_turning(self):
        grid = _free_grid()
        grid.set_world_region(0.6, -1.5, 0.8, 1.5, 100)  # long wall ahead
        dwa = DynamicWindowApproach(LocalPlannerConfig(robot_radius=0.2,
                                                       dt=0.1))
        result = dwa.compute(Pose(0, 0, 0), Twist(0.4, 0),
                             Point2D(2.5, 0), grid)
        # Nothing feasible: survival fallback must at least turn.
        self.assertFalse(result.feasible)
        self.assertGreaterEqual(abs(result.angular), 0.15)
        self.assertIn("survival", result.reason)

    def test_avoids_track_crossing(self):
        grid = _free_grid()
        dwa = DynamicWindowApproach(LocalPlannerConfig(robot_radius=0.2,
                                                       dt=0.1))
        track = TrackedObstacle(1, Point2D(1.0, 0.0),
                                Point2D(0.0, 0.5), 0.25, 5, 0)
        result = dwa.compute(Pose(0, 0, 0), Twist(0.5, 0),
                             Point2D(3, 0), grid, [track])
        self.assertTrue(result.feasible)
        # The chosen command must never touch the obstacle's prediction.
        x = y = 0.0
        th = 0.0
        v, w = result.linear, result.angular
        for i in range(1, 15):
            t = i * 0.1
            if abs(w) < 1e-9:
                x += v * 0.1 * math.cos(th)
                y += v * 0.1 * math.sin(th)
            else:
                x += (v / w) * (math.sin(th + w * 0.1) - math.sin(th))
                y -= (v / w) * (math.cos(th + w * 0.1) - math.cos(th))
                th += w * 0.1
            obs = (1.0, 0.5 * t)
            self.assertGreater(math.hypot(x - obs[0], y - obs[1]),
                               0.45 - 0.02)

    def test_safety_fields_and_cache(self):
        grid = _free_grid(0.1, 40)
        grid.set_world_region(-0.1, -0.1, 0.1, 0.1, 100)
        blocked, dist = build_safety_fields(grid, robot_radius=0.2)
        self.assertTrue(blocked[20, 20])
        self.assertGreater(dist[25, 25], dist[22, 22])
        dwa = DynamicWindowApproach(LocalPlannerConfig())
        dwa._safety_fields(grid)
        cache = dwa._field_cache
        dwa._safety_fields(grid)          # unchanged -> same cache object
        self.assertIs(dwa._field_cache, cache)
        grid.set_cell(30, 30, 100)        # mutation invalidates
        dwa._safety_fields(grid)
        self.assertIsNot(dwa._field_cache, cache)


class TestPotentialField(unittest.TestCase):
    def test_repulsion_pushes_away(self):
        grid = _free_grid()
        grid.set_world_region(1.0, -0.5, 1.2, 0.5, 100)
        field = PotentialField(PotentialFieldConfig())
        force = field.compute_force(Pose(0.5, 0, 0), Point2D(-3, 0), grid)
        self.assertLess(force.x, 0.0)   # pushed back from the wall

    def test_attraction_pulls_toward_goal(self):
        field = PotentialField(PotentialFieldConfig())
        force = field.compute_force(Pose(0, 0, 0), Point2D(3, 0))
        self.assertGreater(force.x, 0.0)

    def test_command_and_goal_tolerance(self):
        grid = _free_grid()
        field = PotentialField(PotentialFieldConfig())
        command = field.compute_command(Pose(0, 0, 0), Point2D(3, 0),
                                        dt=0.1, grid=grid)
        self.assertGreater(command.linear, 0.0)
        done = field.compute_command(Pose(2.95, 0, 0), Point2D(3, 0),
                                     dt=0.1, grid=grid)
        self.assertEqual((done.linear, done.angular), (0.0, 0.0))

    def test_track_repulsion(self):
        field = PotentialField(PotentialFieldConfig())
        track = TrackedObstacle(1, Point2D(0.5, 0), Point2D(0, 0), 0.3, 5, 0)
        force = field.compute_force(Pose(0, 0, 0), Point2D(0, 3), None,
                                    [track])
        self.assertLess(force.x, 0.0)


class TestVelocityObstacle(unittest.TestCase):
    def test_avoids_moving_obstacle(self):
        vo = VelocityObstacle(LocalPlannerConfig(robot_radius=0.2, dt=0.1))
        track = TrackedObstacle(1, Point2D(1.0, 0.0),
                                Point2D(0.0, 0.5), 0.25, 5, 0)
        result = vo.compute(Pose(0, 0, 0), Twist(0.5, 0), Point2D(3, 0),
                            [track])
        self.assertTrue(result.feasible, result.reason)
        # Verify by forward simulation against the obstacle prediction.
        v, w = result.linear, result.angular
        x = y = th = 0.0
        for i in range(1, 14):
            t = i * 0.15
            if abs(w) < 1e-9:
                x += v * 0.15 * math.cos(th)
                y += v * 0.15 * math.sin(th)
            else:
                x += (v / w) * (math.sin(th + w * 0.15) - math.sin(th))
                y -= (v / w) * (math.cos(th + w * 0.15) - math.cos(th))
                th += w * 0.15
            self.assertGreater(
                math.hypot(x - 1.0, y - 0.5 * t), 0.45 - 0.02)

    def test_no_tracks_is_infeasible(self):
        vo = VelocityObstacle(LocalPlannerConfig())
        result = vo.compute(Pose(), Twist(0.3, 0), Point2D(2, 0), [])
        self.assertFalse(result.feasible)

    def test_all_blocked_brakes(self):
        vo = VelocityObstacle(LocalPlannerConfig(robot_radius=0.2))
        # Wall of obstacles directly ahead spanning the corridor.
        tracks = [TrackedObstacle(i, Point2D(0.6, -0.4 + 0.3 * i),
                                  Point2D(0, 0), 0.2, 5, 0)
                  for i in range(4)]
        result = vo.compute(Pose(0, 0, 0), Twist(0.0, 0), Point2D(3, 0),
                            tracks)
        if not result.feasible:
            self.assertEqual((result.linear, result.angular), (0.0, 0.0))


class TestEmergencyStop(unittest.TestCase):
    def test_trigger_latch_release(self):
        grid = _free_grid(0.1, 60)
        stop = EmergencyStop(robot_radius=0.2)
        # Obstacle within the stopping corridor at 0.6 m/s (0.37 m).
        grid.set_world_region(0.25, -1.5, 0.45, 1.5, 100)
        state = stop.update(Pose(0, 0, 0), Twist(0.6, 0), grid=grid)
        self.assertTrue(state.triggered)
        # Replacing the wall with a farther one inside the *release*
        # corridor (0.56 m) must keep the latch engaged.
        grid.set_world_region(0.25, -1.5, 2.5, 1.5, 0)
        grid.set_world_region(0.45, -1.5, 0.65, 1.5, 100)
        state = stop.update(Pose(0, 0, 0), Twist(0.6, 0), grid=grid)
        self.assertTrue(state.triggered)
        self.assertIn("clearance", state.reason)
        # Fully clear corridor -> release.
        grid.set_world_region(0.45, -1.5, 2.5, 1.5, 0)
        state = stop.update(Pose(0, 0, 0), Twist(0.6, 0), grid=grid)
        self.assertFalse(state.triggered)

    def test_track_triggers_stop(self):
        stop = EmergencyStop(robot_radius=0.2)
        track = TrackedObstacle(1, Point2D(0.4, 0), Point2D(0, 0), 0.1, 5, 0)
        state = stop.update(Pose(0, 0, 0), Twist(0.4, 0), tracks=[track])
        self.assertTrue(state.triggered)
        self.assertIn("track", state.reason)

    def test_clear_ahead_does_not_trigger(self):
        stop = EmergencyStop(robot_radius=0.2)
        state = stop.update(Pose(0, 0, 0), Twist(0.4, 0))
        self.assertFalse(state.triggered)


class TestAvoidanceController(unittest.TestCase):
    def test_emergency_has_priority(self):
        grid = _free_grid()
        grid.set_world_region(0.25, -1.5, 0.45, 1.5, 100)
        controller = AvoidanceController(ObstacleConfig(command_smoothing=0.0))
        command = controller.compute_command(Pose(0, 0, 0), Twist(0.6, 0),
                                             Point2D(2.5, 0), grid=grid)
        self.assertEqual((command.linear, command.angular), (0.0, 0.0))
        self.assertEqual(controller.last_method, "emergency_stop")

    def test_dwa_on_clear_grid(self):
        controller = AvoidanceController(ObstacleConfig(command_smoothing=0.0))
        command = controller.compute_command(Pose(0, 0, 0), Twist(0.4, 0),
                                             Point2D(2.5, 0),
                                             grid=_free_grid())
        self.assertGreater(command.linear, 0.0)
        self.assertEqual(controller.last_method, "dwa")

    def test_field_fallback_without_map(self):
        controller = AvoidanceController(ObstacleConfig(command_smoothing=0.0))
        command = controller.compute_command(Pose(0, 0, 0), Twist(0.3, 0),
                                             Point2D(3, 0), grid=None)
        self.assertEqual(controller.last_method, "potential_field")
        self.assertGreater(command.linear, 0.0)

    def test_reset_clears_state(self):
        controller = AvoidanceController()
        controller.compute_command(Pose(), Twist(), Point2D(1, 0))
        controller.reset()
        self.assertEqual(controller.last_method, "none")


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
