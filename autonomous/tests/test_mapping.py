"""Tests for the mapping subsystem."""
import math
import os
import tempfile
import unittest

import numpy as np

from autonomous.localization import Pose, Point2D
from autonomous.mapping import (FREE, GridMap, MapBuilder, MapManager,
                                MapUpdater, MappingConfig, OCCUPIED,
                                UNKNOWN, OccupancyGrid, PointCloudMap,
                                bresenham_line, map_loader, map_saver,
                                map_visualizer, probability_to_log_odds,
                                log_odds_to_probability)
from autonomous.mapping import GridSLAM


def _simple_scan(max_range=5.0, n=60, range_value=2.0):
    angles = np.linspace(-math.pi / 2, math.pi / 2, n)
    ranges = np.full_like(angles, range_value)
    return ranges, angles


class TestOccupancyGrid(unittest.TestCase):
    def test_frame_roundtrip(self):
        grid = OccupancyGrid(0.1, 100, 100, origin=Pose(-5, -5, 0))
        col, row = grid.world_to_grid(1.23, 4.56)
        x, y = grid.grid_to_world(col, row)
        self.assertLessEqual(abs(x - 1.23), 0.1)
        self.assertLessEqual(abs(y - 4.56), 0.1)
        self.assertTrue((col, row) == grid.world_to_grid(x, y))

    def test_defaults_and_accessors(self):
        grid = OccupancyGrid(0.1, 10, 10)
        self.assertEqual(grid.get_cell(5, 5), UNKNOWN)
        self.assertFalse(grid.is_free(5, 5))
        self.assertTrue(grid.is_free(5, 5, allow_unknown=True))
        grid.set_cell(5, 5, OCCUPIED)
        self.assertTrue(grid.is_occupied(5, 5))
        self.assertEqual(grid.get_occupied_cells(), [(5, 5)])
        self.assertEqual(grid.get_cell(-1, 0), UNKNOWN)   # out of bounds
        self.assertEqual(grid.version, 1)

    def test_world_region(self):
        grid = OccupancyGrid(0.1, 50, 50, origin=Pose(-2.5, -2.5, 0))
        grid.data[:] = FREE
        grid.set_world_region(0.0, 0.0, 1.0, 1.0, OCCUPIED)
        col, row = grid.world_to_grid(0.5, 0.5)
        self.assertTrue(grid.is_occupied(col, row))
        col, row = grid.world_to_grid(1.5, 0.5)
        self.assertFalse(grid.is_occupied(col, row))

    def test_inflate(self):
        grid = OccupancyGrid(0.1, 30, 30, origin=Pose(-1.5, -1.5, 0))
        grid.data[:] = FREE
        grid.set_cell(15, 15, OCCUPIED)
        inflated = grid.inflate(0.25)  # ~2.5 cells
        occupied = inflated.get_occupied_cells()
        self.assertGreater(len(occupied), 1)
        self.assertIn((15, 15), occupied)
        # Original untouched.
        self.assertEqual(len(grid.get_occupied_cells()), 1)

    def test_clone_and_ascii(self):
        grid = OccupancyGrid(0.1, 20, 20, origin=Pose(-1, -1, 0))
        grid.data[:] = FREE
        grid.set_cell(10, 10, OCCUPIED)
        clone = grid.clone()
        clone.set_cell(0, 0, OCCUPIED)
        self.assertFalse(grid.is_occupied(0, 0))
        text = grid.to_ascii(max_width=20)
        self.assertIn("#", text)
        self.assertIn(".", text)

    def test_invalid_construction(self):
        with self.assertRaises(ValueError):
            OccupancyGrid(0.0, 10, 10)
        with self.assertRaises(ValueError):
            OccupancyGrid(0.1, 0, 10)

    def test_bresenham(self):
        cells = bresenham_line(0, 0, 3, 0)
        self.assertEqual(cells, [(0, 0), (1, 0), (2, 0), (3, 0)])
        diag = bresenham_line(0, 0, 2, 2)
        self.assertEqual(len(diag), 3)


class TestGridMap(unittest.TestCase):
    def test_log_odds_updates(self):
        gm = GridMap(0.1, 20, 20, p_hit=0.9, p_miss=0.1)
        for _ in range(6):
            gm.update_hit(5, 5)
        self.assertTrue(gm.is_occupied(5, 5))
        for _ in range(20):
            gm.update_miss(5, 5)
        self.assertTrue(gm.is_free(5, 5))

    def test_roundtrip_conversions(self):
        self.assertAlmostEqual(log_odds_to_probability(
            probability_to_log_odds(0.8)), 0.8, delta=1e-9)
        with self.assertRaises(ValueError):
            GridMap(0.1, 5, 5, p_hit=0.3)   # p_hit must exceed 0.5

    def test_to_occupancy_grid(self):
        gm = GridMap(0.1, 20, 20)
        gm.update_hit(10, 10)
        for _ in range(3):     # a single miss (p=0.4) is not yet "free"
            gm.update_miss(0, 0)
        og = gm.to_occupancy_grid()
        self.assertEqual(og.get_cell(10, 10), OCCUPIED)
        self.assertEqual(og.get_cell(0, 0), FREE)
        self.assertEqual(og.get_cell(15, 15), UNKNOWN)

    def test_decay_and_bulk(self):
        gm = GridMap(0.1, 10, 10)
        gm.update_hit(5, 5)
        gm.update_cells([1, 2], [1, 2], hit=True)
        self.assertGreater(gm.probability(5, 5), 0.6)
        gm.decay(0.3)
        self.assertLess(gm.probability(5, 5), 0.6)


class TestMapBuilder(unittest.TestCase):
    def test_scan_marks_hits_and_free(self):
        gm = GridMap(0.1, 100, 100, origin=Pose(-5, -5, 0))
        builder = MapBuilder(gm, max_range=5.0)
        ranges, angles = _simple_scan(range_value=2.0)
        used = builder.integrate_scan(Pose(0, 0, 0), ranges, angles)
        self.assertEqual(used, len(ranges))
        og = gm.to_occupancy_grid()
        hits = og.get_occupied_cells()
        self.assertGreater(len(hits), 10)
        # The forward beam hits ~2 m ahead; sideways beams land near
        # x ~ 0 (the scan is an arc, not a wall).
        xs = [og.grid_to_world(c, r)[0] for c, r in hits]
        self.assertTrue(any(1.8 < x < 2.2 for x in xs))
        self.assertTrue(all(-0.3 <= x <= 2.3 for x in xs))
        # Free cells along the central beam (two sweeps: one miss
        # update lands at p=0.4, two bring it below the 0.35 threshold).
        builder.integrate_scan(Pose(0, 0, 0), ranges, angles)
        col_free, row_free = gm.world_to_grid(1.0, 0.0)
        self.assertTrue(gm.is_free(col_free, row_free))

    def test_out_of_range_beam_marks_no_hit(self):
        gm = GridMap(0.1, 100, 100, origin=Pose(-5, -5, 0))
        builder = MapBuilder(gm, max_range=3.0)
        ranges, angles = _simple_scan(range_value=5.0)
        builder.integrate_scan(Pose(0, 0, 0), ranges, angles)
        self.assertEqual(len(gm.get_occupied_cells()), 0)

    def test_vectorized_matches_basic(self):
        # Sparse forward-cone beams so no ray crosses another beam's
        # endpoint (log-odds updates are order-sensitive when they do).
        gm1 = GridMap(0.1, 100, 100, origin=Pose(-5, -5, 0))
        gm2 = GridMap(0.1, 100, 100, origin=Pose(-5, -5, 0))
        b1, b2 = MapBuilder(gm1, 5.0), MapBuilder(gm2, 5.0)
        angles = np.array([-0.4, -0.2, 0.0, 0.2, 0.4])
        ranges = np.full_like(angles, 2.0)
        b1.integrate_scan(Pose(0.2, -0.3, 0.4), ranges, angles)
        b2.integrate_scan_vectorized(Pose(0.2, -0.3, 0.4), ranges, angles)
        np.testing.assert_allclose(gm1.log_odds, gm2.log_odds, atol=1e-9)


class TestMapUpdater(unittest.TestCase):
    def test_mark_and_clear_circle(self):
        gm = GridMap(0.1, 40, 40, origin=Pose(-2, -2, 0))
        updater = MapUpdater(gm)
        updater.mark_circle(0, 0, 0.2)
        self.assertGreater(len(gm.get_occupied_cells()), 0)
        updater.clear_circle(0, 0, 0.3)
        self.assertEqual(len(gm.get_occupied_cells()), 0)

    def test_polygon_marking(self):
        gm = GridMap(0.1, 40, 40, origin=Pose(-2, -2, 0))
        updater = MapUpdater(gm)
        updater.mark_polygon([(0, 0), (1, 0), (1, 1), (0, 1)])
        col, row = gm.world_to_grid(0.5, 0.5)
        self.assertTrue(gm.is_occupied(col, row))
        col, row = gm.world_to_grid(1.5, 1.5)
        self.assertFalse(gm.is_occupied(col, row))
        with self.assertRaises(ValueError):
            updater.mark_polygon([(0, 0)])

    def test_merge_requires_matching_geometry(self):
        a = GridMap(0.1, 20, 20)
        b = GridMap(0.2, 20, 20)
        updater = MapUpdater(a)
        with self.assertRaises(ValueError):
            updater.merge(b)


class TestPointCloudMap(unittest.TestCase):
    def test_add_and_downsample(self):
        cloud = PointCloudMap()
        rng = np.random.default_rng(0)
        dense = rng.uniform(-1, 1, size=(2000, 3))
        cloud.add_points(dense)
        self.assertEqual(len(cloud), 2000)
        down = cloud.voxel_downsample(leaf_size=0.5)
        self.assertLess(len(down), 200)
        self.assertGreater(len(down), 10)

    def test_project_to_grid(self):
        cloud = PointCloudMap()
        cloud.add_points([[0, 0, 0.5], [1, 1, 0.5], [1, 1, 2.0]])
        grid = cloud.project_to_occupancy_grid(resolution=0.2,
                                               z_range=(0.0, 1.0))
        self.assertEqual(len(grid.get_occupied_cells()), 2)

    def test_bounds_crop_clear(self):
        cloud = PointCloudMap()
        cloud.add_points([[0, 0, 0], [5, 5, 0]])
        lo, hi = cloud.bounds()
        self.assertEqual(lo.tolist(), [0, 0, 0])
        cloud.crop((0, 1), (0, 1))
        self.assertEqual(len(cloud), 1)
        cloud.clear()
        self.assertIsNone(cloud.bounds())


class TestSaveLoad(unittest.TestCase):
    def test_pgm_roundtrip(self):
        gm = GridMap(0.1, 60, 60, origin=Pose(-3, -3, 0))
        ranges, angles = _simple_scan(range_value=2.0)
        MapBuilder(gm, max_range=5.0).integrate_scan(Pose(0, 0, 0),
                                                     ranges, angles)
        original = gm.to_occupancy_grid()
        with tempfile.TemporaryDirectory() as tmp:
            base = os.path.join(tmp, "map")
            yaml_path = map_saver.save_map_pgm(original, base)
            self.assertTrue(os.path.exists(yaml_path))
            loaded = map_loader.load_map_pgm(yaml_path)
            self.assertEqual(loaded.width, original.width)
            np.testing.assert_array_equal(loaded.data, original.data)

    def test_npz_roundtrip(self):
        grid = OccupancyGrid(0.1, 25, 25, origin=Pose(-1, -2, 0.3))
        grid.data[:] = FREE
        grid.set_cell(12, 12, OCCUPIED)
        with tempfile.TemporaryDirectory() as tmp:
            path = map_saver.save_map_npz(grid, os.path.join(tmp, "m"))
            loaded = map_loader.load_map_npz(path)
            np.testing.assert_array_equal(loaded.data, grid.data)
            self.assertAlmostEqual(loaded.origin.y, -2.0)

    def test_grid_map_save_and_load(self):
        gm = GridMap(0.1, 30, 30)
        gm.update_hit(15, 15)
        with tempfile.TemporaryDirectory() as tmp:
            base = os.path.join(tmp, "gm")
            map_saver.save_grid_map(gm, base)
            restored = map_loader.load_grid_map(base + ".yaml")
            self.assertTrue(restored.is_occupied(15, 15))

    def test_broken_pgm_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "bad.pgm")
            with open(path, "wb") as handle:
                handle.write(b"P2\n1 1\n255\n")   # ASCII P2, not binary P5
            with self.assertRaises(ValueError):
                map_loader._read_pgm(path)


class TestGridSLAM(unittest.TestCase):
    LANDMARKS = np.array([[2, 0.5], [2.5, -1], [1.8, 1.5],
                          [3, 0.2], [2.2, -0.6], [1.5, 2], [2.8, 1],
                          [1.6, -1.5]])

    @staticmethod
    def _scan(pose):
        dx = TestGridSLAM.LANDMARKS[:, 0] - pose[0]
        dy = TestGridSLAM.LANDMARKS[:, 1] - pose[1]
        r = np.hypot(dx, dy)
        b = np.mod(np.arctan2(dy, dx) - pose[2] + math.pi,
                   2 * math.pi) - math.pi
        return r, b

    def test_tracks_truth_despite_odometry_drift(self):
        cfg = MappingConfig(resolution=0.1, map_width_cells=120,
                            map_height_cells=120, map_origin=(-6, -6, 0))
        slam = GridSLAM(cfg)
        true = np.array([0.0, 0.0, 0.0])
        ranges, bearings = self._scan(true)
        slam.step(ranges, bearings, 0, 0, 0.1)
        for _ in range(10):
            true += np.array([0.05, 0.0, 0.0])   # true motion: 5 cm/step
            ranges, bearings = self._scan(true)
            pose = slam.step(ranges, bearings, v=0.8, w=0.0, dt=0.1)
            # odometry claims 8 cm/step -> raw drift would be 0.3 m
        self.assertLess(abs(pose.x - true[0]), 0.08)
        self.assertLess(slam.steps, 15)
        self.assertGreater(len(slam.get_planning_grid()
                               .get_occupied_cells()), 5)

    def test_reset(self):
        slam = GridSLAM(MappingConfig())
        ranges, bearings = self._scan([0, 0, 0])
        slam.step(ranges, bearings, 0, 0, 0.1)
        slam.reset(Pose(5, 5, 0))
        self.assertAlmostEqual(slam.pose.x, 5.0)
        self.assertEqual(float(np.max(np.abs(slam.map.log_odds))), 0.0)


class TestMapManager(unittest.TestCase):
    def test_build_and_plan_grid(self):
        mm = MapManager(MappingConfig(resolution=0.1, map_width_cells=100,
                                      map_height_cells=100,
                                      map_origin=(-5, -5, 0)))
        ranges, angles = _simple_scan(range_value=2.0)
        mm.integrate_scan(Pose(0, 0, 0), ranges, angles)
        planning = mm.get_planning_grid(inflation_radius=0.2)
        self.assertGreater(len(planning.get_occupied_cells()),
                           len(mm.get_planning_grid()
                               .get_occupied_cells()))
        known, occupied = mm.map_coverage()
        self.assertGreater(known, 0)
        self.assertGreater(occupied, 0)
        # Probe the centre of the forward beam's hit cell (a boundary
        # coordinate could fall in the adjacent cell).
        self.assertTrue(mm.is_occupied_world(1.95, 0.05))

    def test_mark_and_clear(self):
        mm = MapManager(MappingConfig())
        mm.mark_obstacle(0.0, 0.0)
        self.assertTrue(mm.is_occupied_world(0.0, 0.0))
        mm.clear_area(-1, -1, 1, 1)
        self.assertFalse(mm.is_occupied_world(0.0, 0.0))

    def test_npz_persistence(self):
        mm = MapManager(MappingConfig())
        mm.mark_obstacle(0.5, 0.5)
        with tempfile.TemporaryDirectory() as tmp:
            path = mm.save(os.path.join(tmp, "map"), npz=True)
            fresh = MapManager(MappingConfig())
            fresh.load_npz(path)
            self.assertTrue(fresh.is_occupied_world(0.5, 0.5))

    def test_ascii_rendering(self):
        grid = OccupancyGrid(0.1, 20, 20, origin=Pose(-1, -1, 0))
        grid.data[:] = FREE
        grid.set_cell(10, 10, OCCUPIED)
        text = map_visualizer.render_ascii(
            grid, path=[Point2D(0, 0)], robot=Pose(0.1, 0.1, 0))
        self.assertIn("@", text)
        self.assertIn("o", text)


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
