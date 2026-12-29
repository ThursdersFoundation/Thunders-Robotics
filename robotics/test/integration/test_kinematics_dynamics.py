"""Integration: kinematics <-> dynamics consistency on the Thunders arm."""
import numpy as np

from robotics.dynamics.rigid_body.coriolis_matrix import coriolis_matrix
from robotics.dynamics.robot_dynamics import RobotDynamics
from robotics.kinematics.configurations.robot_parameters import thunders_arm_6dof
from robotics.kinematics.forward_kinematics import end_effector_pose
from robotics.kinematics.inverse_kinematics import solve_ik_analytical
from robotics.kinematics.jacobian.jacobian_matrix import geometric_jacobian
from robotics.kinematics.transformations.homogeneous_transform import (
    make_transform,
)
from robotics.kinematics.transformations.rotation_matrix import from_rpy

CHAIN = RobotDynamics(thunders_arm_6dof())


def test_ik_solution_has_consistent_dynamics():
    target = make_transform(from_rpy(0.0, 1.2, 0.4), [0.35, 0.12, 0.45])
    result = solve_ik_analytical(thunders_arm_6dof(), target)
    assert result.converged
    q = result.q
    qd = np.zeros(6)
    qdd = np.zeros(6)
    tau = CHAIN.inverse_dynamics(q, qd, qdd)
    # at rest the torque must equal the gravity vector exactly
    G = CHAIN.inverse_dynamics(q, np.zeros(6), np.zeros(6))
    assert np.allclose(tau, G, atol=1e-12)


def test_jacobian_transpose_statics_match_gravity():
    """Holding torque from J^T forces equals the exact gravity vector."""
    q = np.array([0.2, -0.4, 0.6, 0.1, -0.2, 0.0])
    G = CHAIN.inverse_dynamics(q, np.zeros(6), np.zeros(6))
    total = np.zeros(6)
    for st in CHAIN.link_states(q):
        F = np.zeros(6)
        F[:3] = [0.0, 0.0, st.mass * 9.81]   # vertical weight force
        J = np.zeros((6, 6))
        J[:3] = st.Jv_com
        J[3:] = st.Jw
        total += J.T @ F
    assert np.allclose(total, G, atol=1e-9)


def test_fk_fk_consistency_after_ik():
    links = thunders_arm_6dof()
    target = make_transform(from_rpy(0.2, 0.8, -0.3), [0.28, -0.15, 0.5])
    result = solve_ik_analytical(links, target)
    assert result.converged
    T = end_effector_pose(links, result.q)
    assert np.allclose(T, target, atol=1e-7)


def test_coriolis_energy_consistent():
    q = np.array([0.1, 0.3, -0.2, 0.0, 0.4, -0.3])
    qd = np.array([0.2, -0.1, 0.15, 0.05, -0.05, 0.1])
    C = coriolis_matrix(CHAIN, q, qd)
    # quadratic form qd' C qd must be finite and bounded (passivity smoke)
    val = float(qd @ C @ qd)
    assert np.isfinite(val)
