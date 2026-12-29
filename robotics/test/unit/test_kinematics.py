"""Unit tests: kinematics, transformations, configurations."""
import numpy as np
import pytest

from robotics.kinematics.configurations.joint_config import JointConfig
from robotics.kinematics.configurations.robot_parameters import (
    THUNDERS_OMNI_BASE,
    thunders_arm_6dof,
    thunders_arm_joint_limits,
)
from robotics.kinematics.forward_kinematics import (
    end_effector_pose,
    end_effector_position,
    forward_kinematics,
)
from robotics.kinematics.inverse_kinematics import (
    solve_ik_analytical,
    solve_ik_dls,
    solve_ik_gauss_newton,
    solve_ik_nullspace,
    solve_ik_pseudo_inverse,
)
from robotics.kinematics.jacobian.jacobian_matrix import (
    condition_number,
    geometric_jacobian,
    manipulability,
    numerical_jacobian,
)
from robotics.kinematics.transformations.coordinate_transform import FrameTree
from robotics.kinematics.transformations.euler_angles import (
    body_rates_to_rpy_rates,
    matrix_from_zyz,
    rpy_rates_to_body_rates,
    zyz_from_matrix,
)
from robotics.kinematics.transformations.homogeneous_transform import (
    apply,
    inverse,
    make_transform,
    pose_error,
    transform_wrench,
)
from robotics.kinematics.transformations.quaternion import (
    from_axis_angle as quat_from_axis_angle,
    from_rotation_matrix,
    integrate,
    rotate_vector,
    slerp,
    to_rotation_matrix,
)
from robotics.kinematics.transformations.rotation_matrix import (
    from_axis_angle,
    from_rpy,
    to_axis_angle,
    to_rpy,
)


RNG = np.random.default_rng(42)
LINKS = thunders_arm_6dof()


class TestForwardKinematics:
    def test_home_pose_is_straight_up(self):
        T = end_effector_pose(LINKS, [0.0] * 6)
        assert T[2, 3] == pytest.approx(0.80, abs=1e-9)
        assert T[0, 3] == pytest.approx(0.0, abs=1e-9)

    def test_transform_list_matches_length(self):
        Ts = forward_kinematics(LINKS, [0.1] * 6)
        assert len(Ts) == 6
        assert Ts[-1].shape == (4, 4)

    def test_fk_of_zero_equals_identity_for_zero_offsets(self):
        zero_links = [(0.0, 0.0, 0.0, 0.0), (0.5, 0.0, 0.0, 0.0)]
        T = end_effector_pose(zero_links, [0.0, 0.0])
        assert np.allclose(T, np.array([[1, 0, 0, 0.5],
                                        [0, 1, 0, 0],
                                        [0, 0, 1, 0],
                                        [0, 0, 0, 1.0]]))

    def test_length_mismatch_raises(self):
        with pytest.raises(ValueError):
            forward_kinematics(LINKS, [0.0, 0.0])


class TestAnalyticalIK:
    def test_roundtrip_reaches_target(self):
        target = make_transform(from_rpy(0.0, 1.2, 0.4), [0.35, 0.12, 0.45])
        result = solve_ik_analytical(LINKS, target)
        assert result.converged
        T = end_effector_pose(LINKS, result.q)
        assert np.allclose(T[:3, 3], target[:3, 3], atol=1e-8)
        assert np.allclose(T[:3, :3], target[:3, :3], atol=1e-8)

    def test_multiple_targets(self):
        rng = np.random.default_rng(7)
        for _ in range(8):
            target = make_transform(
                from_axis_angle(rng.normal(size=3), rng.uniform(0.2, 2.5)),
                rng.uniform([-0.3, -0.3, 0.25], [0.3, 0.3, 0.55]))
            result = solve_ik_analytical(LINKS, target)
            assert result.converged, f"target {target[:3, 3]}"

    def test_unreachable_target_reported(self):
        target = make_transform(np.eye(3), [5.0, 0.0, 0.0])
        result = solve_ik_analytical(LINKS, target)
        assert not result.converged


class TestNumericalIK:
    def test_dls_roundtrip(self):
        target = make_transform(from_rpy(0.1, 0.9, 0.0), [0.30, -0.10, 0.50])
        rng = np.random.default_rng(3)
        result = solve_ik_dls(LINKS, target, rng.uniform(-0.4, 0.4, 6))
        assert result.converged
        assert result.position_error < 1e-8

    def test_gauss_newton_converges(self):
        target = make_transform(np.eye(3), [0.25, 0.15, 0.45])
        result = solve_ik_gauss_newton(LINKS, target, np.zeros(6))
        assert result.converged

    def test_pseudo_inverse_and_nullspace(self):
        target = make_transform(from_axis_angle([0, 1, 0], 0.8),
                                [0.30, -0.10, 0.50])
        r1 = solve_ik_pseudo_inverse(LINKS, target, np.zeros(6) + 0.1)
        r2 = solve_ik_nullspace(LINKS, target, np.zeros(6) + 0.1, np.zeros(6))
        assert r1.converged and r2.converged


class TestJacobian:
    def test_geometric_matches_numerical(self):
        worst = 0.0
        for _ in range(5):
            q = RNG.uniform(-1, 1, 6)
            J = geometric_jacobian(LINKS, q)
            Jn = numerical_jacobian(LINKS, q)
            worst = max(worst, float(np.abs(J - Jn).max()))
        assert worst < 1e-6

    def test_manipulability_and_condition(self):
        q = np.zeros(6)
        J = geometric_jacobian(LINKS, q)
        assert manipulability(J) >= 0.0
        assert condition_number(J) >= 1.0


class TestTransformations:
    def test_rotation_matrix_quaternion_roundtrip(self):
        for _ in range(20):
            R = from_axis_angle(RNG.normal(size=3), RNG.uniform(0.05, 3.0))
            assert np.allclose(to_rotation_matrix(from_rotation_matrix(R)),
                               R, atol=1e-9)

    def test_axis_angle_roundtrip(self):
        R = from_axis_angle([0, 0, 1], 1.2)
        axis, angle = to_axis_angle(R)
        assert angle == pytest.approx(1.2, abs=1e-9)
        assert np.allclose(axis, [0, 0, 1], atol=1e-9)

    def test_rpy_roundtrip(self):
        for _ in range(20):
            R = from_axis_angle(RNG.normal(size=3), RNG.uniform(0.05, 2.9))
            assert np.allclose(from_rpy(*to_rpy(R)), R, atol=1e-8)

    def test_zyz_roundtrip(self):
        for _ in range(20):
            R = from_axis_angle(RNG.normal(size=3), RNG.uniform(0.05, 3.0))
            a, b, c = zyz_from_matrix(R)
            assert np.allclose(matrix_from_zyz(a, b, c), R, atol=1e-8)

    def test_euler_rate_maps_are_inverse(self):
        phi, theta = 0.2, 0.4
        rates = np.array([0.3, -0.2, 0.5])
        omega = rpy_rates_to_body_rates(phi, theta, rates)
        assert np.allclose(body_rates_to_rpy_rates(phi, theta, omega),
                           rates, atol=1e-10)

    def test_homogeneous_inverse(self):
        T = make_transform(from_axis_angle([1, 2, 3], 0.7), [1, -2, 0.5])
        assert np.allclose(T @ inverse(T), np.eye(4), atol=1e-12)

    def test_quaternion_rotates_vector(self):
        q = quat_from_axis_angle([0, 0, 1], np.pi / 2)
        assert np.allclose(rotate_vector(q, [1, 0, 0]), [0, 1, 0], atol=1e-12)

    def test_quaternion_integration_norm(self):
        q = np.array([1.0, 0.0, 0.0, 0.0])
        for _ in range(100):
            q = integrate(q, [0.1, 0.2, -0.05], 0.01)
        assert np.linalg.norm(q) == pytest.approx(1.0, abs=1e-12)

    def test_slerp_endpoints(self):
        q0 = quat_from_axis_angle([0, 1, 0], 0.2)
        q1 = quat_from_axis_angle([0, 1, 0], 1.4)
        assert np.allclose(slerp(q0, q1, 0.0), q0, atol=1e-12)
        assert np.allclose(slerp(q0, q1, 1.0), q1, atol=1e-12)

    def test_wrench_transformation(self):
        # force at a lever arm must create the expected torque
        T = make_transform(np.eye(3), [0.0, 0.5, 0.0])
        wrench = transform_wrench(T, np.array([0.0, 0.0, 10.0, 0, 0, 0]))
        assert wrench[3:6] == pytest.approx(np.cross([0, 0.5, 0],
                                                     [0, 0, 10]), abs=1e-12)

    def test_pose_error_zero_for_equal_poses(self):
        T = make_transform(from_rpy(0.3, 0.1, 0.5), [0.1, 0.2, 0.3])
        assert np.linalg.norm(pose_error(T, T)) < 1e-12

    def test_apply_points(self):
        T = make_transform(np.eye(3), [1, 2, 3])
        pts = apply(T, np.array([[0, 0, 0], [1, 1, 1]]))
        assert np.allclose(pts, [[1, 2, 3], [2, 3, 4]])


class TestFrameTree:
    def test_lookup_composes(self):
        tree = FrameTree()
        T_odom_base = make_transform(from_axis_angle([0, 0, 1], 0.5),
                                     [1.0, 2.0, 0.0])
        T_base_lidar = make_transform(np.eye(3), [0.1, 0.0, 0.3])
        tree.add_frame("base_link", "world", T_odom_base)
        tree.add_frame("lidar", "base_link", T_base_lidar)
        point = tree.transform_point("lidar", "world", [0.0, 0.0, 0.0])
        expected = apply(T_odom_base @ T_base_lidar, [0, 0, 0])
        assert np.allclose(point, expected, atol=1e-12)
        back = tree.transform_point("world", "lidar", point)
        assert np.allclose(back, [0, 0, 0], atol=1e-12)

    def test_unknown_frame_raises(self):
        tree = FrameTree()
        tree.add_frame("a", "world")
        with pytest.raises(KeyError):
            tree.lookup("a", "missing")


class TestConfigurations:
    def test_joint_config_interpolation(self):
        a = JointConfig([0.0, 0.0])
        b = JointConfig([1.0, -2.0])
        mid = a.interpolate(b, 0.5)
        assert np.allclose(mid.positions, [0.5, -1.0])

    def test_joint_config_distance(self):
        a = JointConfig([0.0, 0.0])
        b = JointConfig([3.0, 4.0])
        assert a.distance(b) == pytest.approx(5.0)

    def test_random_within_respects_limits(self):
        lower, upper = thunders_arm_joint_limits()
        cfg = JointConfig.random_within(lower, upper,
                                        rng=np.random.default_rng(0))
        assert np.all(cfg.positions >= lower)
        assert np.all(cfg.positions <= upper)

    def test_omni_base_geometry(self):
        assert THUNDERS_OMNI_BASE.n_wheels == 4
        vecs = THUNDERS_OMNI_BASE.wheel_unit_vectors
        assert vecs.shape == (4, 2)
        assert np.allclose(np.linalg.norm(vecs, axis=1), 1.0)
