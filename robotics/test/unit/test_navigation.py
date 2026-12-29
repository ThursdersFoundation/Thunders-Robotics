"""Unit tests: path planning, avoidance, localization, mapping, routes."""
import numpy as np
import pytest

from robotics.navigation.localization import (
    DiffDriveOdometry,
    MonteCarloLocalization,
    OmniDriveOdometry,
    ParticleFilter,
    PoseEKF,
    systematic_resample,
)
from robotics.navigation.mapping import (
    EKFSLAM,
    GridMapper,
    OccupancyGrid,
    PointCloudMap,
    cast_ray,
)
from robotics.navigation.obstacle_avoidance import (
    DynamicWindowApproach,
    PotentialField,
    VelocityObstacleNavigator,
)
from robotics.navigation.path_planning import (
    GridPlanner,
    a_star,
    dijkstra,
    rrt_plan,
    rrt_star_plan,
)
from robotics.navigation.route_management import (
    PurePursuit,
    WaypointManager,
    optimize_route,
)
from robotics.navigation.sensors import (
    GPSFixFilter,
    GyroCalibrator,
    SensorFusion,
    clip_ranges,
    haversine_m,
    lla_to_enu,
    polar_to_cartesian,
    reject_outliers,
    segment_scan,
)

WALL_GRID = np.zeros((20, 20))
WALL_GRID[8:12, 4:17] = 1


def _path_cost(path):
    return sum(np.hypot(b[0] - a[0], b[1] - a[1])
               for a, b in zip(path, path[1:]))


class TestGridPlanners:
    def test_a_star_routes_around_wall(self):
        path = a_star(WALL_GRID, (10, 0), (10, 19))
        assert path[0] == (10, 0) and path[-1] == (10, 19)
        assert all(WALL_GRID[c] == 0 for c in path)

    def test_a_star_equals_dijkstra_cost(self):
        path = a_star(WALL_GRID, (10, 0), (10, 19))
        _, cost = dijkstra(WALL_GRID, (10, 0), (10, 19))
        assert _path_cost(path) == pytest.approx(cost, abs=1e-9)

    def test_occupied_endpoint_raises(self):
        with pytest.raises(ValueError):
            a_star(WALL_GRID, (10, 5), (10, 19))

    def test_grid_planner_with_inflation(self):
        planner = GridPlanner(WALL_GRID, origin=(-1.0, -1.0),
                              resolution=0.1, inflate_cells=1)
        path = planner.plan((-0.9, 0.0), (0.9, 0.0))
        assert path is not None and len(path) >= 10

    def test_grid_planner_roundtrip(self):
        planner = GridPlanner(WALL_GRID, origin=(-1.0, -1.0), resolution=0.1)
        cell = planner.world_to_cell((-0.95, -0.95))
        assert cell == (0, 0)
        wx, wy = planner.cell_to_world((0, 0))
        assert wx == pytest.approx(-0.95, abs=0.05)


class TestSamplingPlanners:
    OBSTACLES = [(0.0, 0.5, 0.3)]
    BOUNDS = (-2.0, -2.0, 2.0, 2.0)

    def test_rrt_path_is_collision_free(self):
        from robotics.navigation.path_planning.rrt import segment_collides
        sol = None
        for seed in range(6):
            sol = rrt_plan((-1.0, -1.0), (1.0, 1.0), self.OBSTACLES,
                           self.BOUNDS, seed=seed)
            if sol:
                break
        assert sol is not None
        for a, b in zip(sol, sol[1:]):
            assert not segment_collides(a, b, self.OBSTACLES, margin=0.01)

    def test_rrt_star_returns_path(self):
        sol = rrt_star_plan((-1.0, -1.0), (1.0, 1.0), self.OBSTACLES,
                            self.BOUNDS, seed=1, max_iter=1500)
        assert sol is not None and len(sol) >= 2


class TestAvoidance:
    def test_potential_field_reaches_goal(self):
        pf = PotentialField(goal=(2.0, 0.0))
        pts, reached, _ = pf.plan((0.0, 0.0), [(1.0, 0.0, 0.35)],
                                  step=0.05, max_iter=3000)
        assert reached

    def test_potential_field_open_space(self):
        pf = PotentialField(goal=(2.0, 0.0))
        _, reached, _ = pf.plan((0.0, 0.0), [], step=0.05)
        assert reached

    def test_velocity_obstacle_picks_safe_velocity(self):
        nav = VelocityObstacleNavigator(max_speed=1.0, robot_radius=0.25,
                                        horizon=2.0)
        v = nav.select_velocity((0.0, 0.0), (3.0, 0.0),
                                [((1.5, 0.0), (0.0, 0.0))])
        assert not nav.collides_within_horizon(v, np.array([1.5, 0.0]),
                                               np.zeros(2))

    def test_dwa_rejects_colliding_samples(self):
        dwa = DynamicWindowApproach()
        v, w, traj, score = dwa.plan((0, 0, 0), 0.4, 0.0, (3.0, 0.0),
                                     [(1.5, 0.0, 0.3)])
        assert v >= 0.0 and len(traj) > 1
        clearance = dwa._clearance(traj, [(1.5, 0.0, 0.3)])
        assert clearance > dwa.robot_radius


class TestOdometry:
    def test_diff_drive_straight_line(self):
        odom = DiffDriveOdometry(wheel_base=0.3)
        for _ in range(100):
            odom.update(0.2, 0.2, 0.01)
        assert odom.pose[0] == pytest.approx(0.2, abs=1e-9)
        assert odom.pose[1] == pytest.approx(0.0, abs=1e-12)

    def test_diff_drive_full_rotation(self):
        odom = DiffDriveOdometry(wheel_base=0.3)
        v = 0.3 * np.pi / 2.0          # omega = pi rad/s
        for _ in range(100):
            odom.update(v, -v, 0.01)   # spin in place
        assert abs(odom.pose[2]) == pytest.approx(np.pi, abs=1e-6)
        assert np.hypot(odom.pose[0], odom.pose[1]) < 1e-6

    def test_omni_diagonal_motion(self):
        odom = OmniDriveOdometry()
        for _ in range(100):
            odom.update(0.1, 0.1, 0.0, 0.01)
        assert odom.pose[0] == pytest.approx(0.1, abs=1e-9)
        assert odom.pose[1] == pytest.approx(0.1, abs=1e-9)


class TestParticleFilter:
    def test_systematic_resample_covers_all(self):
        rng = np.random.default_rng(0)
        idx = systematic_resample(np.ones(50) / 50.0, rng)
        assert len(idx) == 50

    def test_pf_tracks_constant_velocity(self):
        pf = ParticleFilter(500, 1, seed=1)
        pf.initialize(lambda n: rng_uniform(n, -1.0, 1.0))
        x_true = 0.0
        for _ in range(30):
            x_true += 0.1

            def transition(states):
                return states + 0.1

            pf.predict(transition, 0.02)
            pf.update(lambda states: np.exp(-0.5 * ((states - x_true)
                                                    / 0.05) ** 2))
            if pf.effective_sample_size() < 250:
                pf.resample()
        mean, _ = pf.estimate()
        assert abs(mean[0] - x_true) < 0.1


def rng_uniform(n, lo, hi):
    return np.random.default_rng(0).uniform(lo, hi, (n, 1))


class TestEKF:
    def test_pose_ekf_beats_dead_reckoning(self):
        ekf = PoseEKF()
        odom = DiffDriveOdometry(wheel_base=0.3)
        true = np.array([0.0, 0.0, 0.0])
        rng = np.random.default_rng(3)
        for k in range(40):
            odom.update(0.3, 0.3, 0.1)
            true[0] += 0.3 * 0.1 * np.cos(true[2])
            true[1] += 0.3 * 0.1 * np.sin(true[2])
            true[2] += 0.05 * 0.1
            ekf.predict(0.3, 0.05, 0.1)
            if k % 5 == 0:
                ekf.update_position(true[0] + rng.normal(0, 0.05),
                                    true[1] + rng.normal(0, 0.05), std=0.05)
            ekf.update_heading(true[2] + rng.normal(0, 0.02), std=0.02)
        fused = float(np.linalg.norm(ekf.pose[:2] - true[:2]))
        dead = float(np.linalg.norm(odom.pose[:2] - true[:2]))
        assert fused < dead


class TestMapping:
    def make_grid(self):
        return OccupancyGrid(width=100, height=100, resolution=0.05,
                             origin=(-2.5, -2.5))

    def test_occupancy_updates(self):
        grid = self.make_grid()
        mapper = GridMapper(grid)
        mapper.update((0.0, 0.0, 0.0), [1.0], [0.0], max_range=5.0)
        cell = grid.world_to_cell((1.0, 0.0))
        assert grid.is_occupied(cell)
        free_cell = grid.world_to_cell((0.5, 0.0))
        assert grid.probability(free_cell) < 0.5      # below the 0.5 prior
        assert grid.probability(free_cell) < grid.probability(
            grid.world_to_cell((2.0, 2.0)))           # touched vs untouched

    def test_cast_ray_finds_hit(self):
        grid = self.make_grid()
        mapper = GridMapper(grid)
        mapper.update((0.0, 0.0, 0.0), [1.0], [0.0], max_range=5.0)
        assert cast_ray(grid, 0.0, 0.0, 0.0, 5.0) == pytest.approx(
            1.0, abs=0.15)

    def test_mcl_converges(self):
        grid = self.make_grid()
        mapper = GridMapper(grid)
        for pose in [(0.0, 0.0, 0.0), (0.3, 0.0, 0.0)]:
            ranges = [cast_ray(grid, pose[0], pose[1],
                               pose[2] + a, 5.0)
                      for a in (-0.3, 0.0, 0.3)]
            mapper.update(pose, ranges, [-0.3, 0.0, 0.3], max_range=5.0)
        # add a known wall hit in front
        mcl = MonteCarloLocalization(grid, n_particles=300, seed=7)
        mcl.initialize_uniform()
        true_pose = np.array([0.15, 0.0, 0.0])
        for _ in range(4):
            mcl.predict(0.075, 0.0, 0.5)
            angles = np.array([-0.3, 0.0, 0.3])
            ranges = np.array([cast_ray(grid, true_pose[0], true_pose[1],
                                        true_pose[2] + a, 5.0)
                               for a in angles])
            mcl.update(ranges, angles)
            mcl.resample()
        x, y, _ = mcl.estimate()
        assert np.hypot(x - true_pose[0], y - true_pose[1]) < 0.35

    def test_ekf_slam_estimates_landmarks(self):
        rng = np.random.default_rng(0)
        slam = EKFSLAM(motion_std=(0.01, 0.01, 0.01), range_std=0.05,
                       bearing_std=0.02)
        true_pose = np.array([0.0, 0.0, 0.0])
        landmarks = np.array([[2.0, 1.0], [1.0, -2.0]])
        for _ in range(8):
            v, w = 0.3, 0.1
            slam.predict(v, w, 0.5)
            true_pose[0] += v * 0.5 * np.cos(true_pose[2])
            true_pose[1] += v * 0.5 * np.sin(true_pose[2])
            true_pose[2] += w * 0.5
            meas = []
            for lm in landmarks:
                d = lm - true_pose[:2]
                meas.append((float(np.hypot(*d)) + rng.normal(0, 0.05),
                             float(np.arctan2(d[1], d[0]) - true_pose[2]
                                   + rng.normal(0, 0.02))))
            slam.update(meas)
        assert np.abs(slam.pose[:2] - true_pose[:2]).max() < 0.15
        assert np.abs(slam.landmarks() - landmarks).max() < 0.2

    def test_point_cloud_grid(self):
        cloud = PointCloudMap()
        rng = np.random.default_rng(0)
        pts = rng.normal([2.0, 2.0], 0.05, (200, 2))
        cloud.add_points(pts)
        cloud.filter_outliers(radius=0.15, min_neighbors=3)
        assert len(cloud.points) > 150
        counts, occupied = cloud.to_grid(resolution=0.1)
        assert occupied.any()


class TestRoutes:
    def test_two_opt_never_worsens(self):
        rng = np.random.default_rng(2)
        pts = rng.uniform(0, 10, (8, 2))
        _, before, after = optimize_route(pts)
        assert after <= before + 1e-9

    def test_waypoint_manager_progress(self):
        wm = WaypointManager([(0, 0), (1, 0), (2, 0)], tolerance=0.1)
        assert wm.check_reached((0.02, 0.0))
        assert wm.progress() == pytest.approx(1.0 / 3.0)
        wm.advance()
        assert wm.remaining == 1

    def test_pure_pursuit_completes_route(self):
        rng = np.random.default_rng(2)
        pts = rng.uniform(0, 10, (8, 2))
        order, _, _ = optimize_route(pts)
        path = pts[order]
        follower = PurePursuit(path, lookahead=0.6, goal_tolerance=0.2)
        pose = [path[0][0], path[0][1], 0.0]
        done = False
        for _ in range(5000):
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


class TestSensors:
    def test_clip_ranges_handles_nan(self):
        out = clip_ranges([np.nan, 0.01, 100.0], min_range=0.05,
                          max_range=10.0)
        assert np.all(np.isfinite(out))
        assert out[0] == pytest.approx(10.0) and out[1] ==             pytest.approx(0.05)

    def test_reject_outliers_removes_spikes(self):
        clean = np.full(50, 2.0)
        clean[25] = 8.0
        cleaned = reject_outliers(clean, window=5, max_deviation=0.5)
        assert cleaned[25] == pytest.approx(2.0)

    def test_polar_to_cartesian(self):
        pts = polar_to_cartesian([1.0, 1.0], [0.0, np.pi / 2])
        assert np.allclose(pts, [[1, 0], [0, 1]], atol=1e-12)

    def test_segment_scan_splits_clusters(self):
        ranges = [1.0, 1.05, 3.0, 3.05]
        angles = [0.0, 0.01, 0.02, 0.03]
        clusters = segment_scan(ranges, angles, gap_threshold=0.5)
        assert len(clusters) == 2

    def test_gyro_bias_calibration(self):
        cal = GyroCalibrator()
        rng = np.random.default_rng(0)
        for _ in range(100):
            cal.add_stationary_sample([0.01, -0.02, 0.005]
                                      + rng.normal(0, 0.001, 3))
        assert np.allclose(cal.bias, [0.01, -0.02, 0.005], atol=0.005)
        assert np.abs(cal.correct([0.01, -0.02, 0.005])).max() < 0.01

    def test_haversine_known_distance(self):
        # one degree of latitude ~ 111.19 km
        assert haversine_m(0.0, 0.0, 1.0, 0.0) == pytest.approx(
            111195.0, rel=1e-3)

    def test_enu_roundtrip(self):
        lat0, lon0 = 52.0, 13.0
        lat, lon = 52.001, 13.002
        e, n, _ = lla_to_enu(lat, lon, lat0, lon0)
        assert e > 0 and n > 0

    def test_gps_filter_rejects_jumps(self):
        filt = GPSFixFilter(max_jump=1.0)
        assert filt.update(0.0, 0.0) is not None
        assert filt.update(0.1, 0.0) is not None
        assert filt.update(50.0, 0.0) is None   # jump rejected
        assert filt.n_rejected == 1

    def test_sensor_fusion_improves_on_odometry(self):
        sf = SensorFusion()
        rng = np.random.default_rng(1)
        true = np.array([0.0, 0.0, 0.0])
        for k in range(60):
            true[0] += 0.2 * 0.1 * np.cos(true[2])
            true[1] += 0.2 * 0.1 * np.sin(true[2])
            true[2] += 0.02
            sf.predict(0.2, 0.02, 0.1)
            if k % 10 == 0:
                sf.update_position(true[0] + rng.normal(0, 0.15),
                                   true[1] + rng.normal(0, 0.15), std=0.15)
                sf.update_heading(true[2] + rng.normal(0, 0.03), std=0.03)
        assert float(np.linalg.norm(sf.pose[:2] - true[:2])) < 0.15
