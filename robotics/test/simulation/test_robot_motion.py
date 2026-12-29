"""Simulation: closed-loop motion of the platforms."""
import numpy as np

from robotics.dynamics.robot_dynamics import RobotDynamics
from robotics.dynamics.simulation.motion_simulation import (
    simulate_omni_motion,
    twist_from_wheel_speeds,
    wheel_speeds_from_twist,
)
from robotics.dynamics.simulation.physics_model import RigidBody2D
from robotics.kinematics.configurations.robot_parameters import (
    THUNDERS_OMNI_BASE,
    thunders_arm_6dof,
)


def test_omni_wheel_kinematics_roundtrip():
    twist = np.array([0.2, 0.1, 0.3])
    speeds = wheel_speeds_from_twist(THUNDERS_OMNI_BASE, twist)
    recovered = twist_from_wheel_speeds(THUNDERS_OMNI_BASE, speeds)
    assert np.abs(twist - recovered).max() < 1e-9


def test_omni_motion_simulates_arc():
    def twist_fn(t):
        return [0.2, 0.0, 0.5]

    times, poses, twists = simulate_omni_motion(twist_fn, duration=2.0,
                                                dt=0.01)
    assert len(times) == 201
    # with constant body twist the robot drives a circular arc
    radius = 0.2 / 0.5
    center = np.array([0.0, radius])
    for x, y, _ in poses[::40]:
        assert abs(np.hypot(x - center[0], y - center[1]) - radius) < 0.05


def test_omni_motion_noise_bounded():
    def twist_fn(t):
        return [0.1, 0.0, 0.0]

    times, poses, _ = simulate_omni_motion(twist_fn, duration=1.0, dt=0.01,
                                           noise_std=0.01,
                                           rng=np.random.default_rng(0))
    assert poses[-1, 0] == pytest.approx(0.1, abs=0.05)


import pytest  # noqa: E402


def test_chain_free_fall_conserves_energy():
    chain = RobotDynamics(thunders_arm_6dof())
    from robotics.dynamics.simulation.dynamic_simulator import (
        simulate_free_fall,
    )
    times, Q, Qd = simulate_free_fall(chain, [0.0, -0.4, 0.5, 0.0, 0.0, 0.0],
                                      duration=2.0, dt=1e-3)
    e0 = chain.total_energy(Q[0], Qd[0])
    e_mid = chain.total_energy(Q[len(times) // 2], Qd[len(times) // 2])
    e_end = chain.total_energy(Q[-1], Qd[-1])
    assert abs(e_mid - e0) < 1e-3
    assert abs(e_end - e0) < 1e-3


def test_rigid_body_push_spins():
    body = RigidBody2D(mass=4.0, inertia=0.2)
    body.apply_force([2.0, 0.0], [0.0, 0.5])
    state = body.step(0.01)
    assert abs(state[5]) > 0.0        # torque produced rotation
    assert state[3] > 0.0             # force produced translation
