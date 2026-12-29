"""Unit tests: rigid-body dynamics, motors, forces, identification."""
import numpy as np
import pytest

from robotics.dynamics.forces.friction_model import (
    CoulombViscous,
    RollingResistance,
    identify_friction_ls,
)
from robotics.dynamics.forces.force_analysis import (
    compose_wrenches,
    wheel_load_distribution,
)
from robotics.dynamics.forces.torque_calculation import (
    dynamic_torque_required,
    wheel_drive_torque,
)
from robotics.dynamics.identification.parameter_estimation import (
    estimate_friction_parameters,
    estimate_inertia,
)
from robotics.dynamics.identification.system_identification import (
    fit_first_order,
    simulate_first_order,
    step_response_metrics,
)
from robotics.dynamics.motors.dc_motor_model import DCMotor
from robotics.dynamics.motors.motor_torque import (
    gearbox_output,
    reflected_inertia,
    required_motor_torque,
    thermal_check,
)
from robotics.dynamics.motors.servo_motor_model import ServoMotorModel
from robotics.dynamics.motors.stepper_motor_model import StepperMotor
from robotics.dynamics.rigid_body.rigid_body_dynamics import (
    euler_equations,
    inertia_tensor_box,
    parallel_axis,
)
from robotics.dynamics.robot_dynamics import RobotDynamics
from robotics.kinematics.configurations.robot_parameters import (
    THUNDERS_OMNI_BASE,
    thunders_arm_6dof,
)

CHAIN = RobotDynamics(thunders_arm_6dof())
RNG = np.random.default_rng(11)


class TestSerialChain:
    def test_mass_matrix_symmetric_positive_definite(self):
        q = RNG.uniform(-0.8, 0.8, 6)
        M = CHAIN.mass_matrix(q)
        assert np.abs(M - M.T).max() < 1e-12
        assert np.linalg.eigvalsh(M).min() > 0.0

    def test_gravity_matches_potential_gradient(self):
        q = RNG.uniform(-0.8, 0.8, 6)
        G = CHAIN.inverse_dynamics(q, np.zeros(6), np.zeros(6))
        G_fd = np.zeros(6)
        for k in range(6):
            h = 1e-6
            qp, qm = q.copy(), q.copy()
            qp[k] += h
            qm[k] -= h
            G_fd[k] = (CHAIN.potential_energy(qp)
                       - CHAIN.potential_energy(qm)) / (2 * h)
        assert np.abs(G - G_fd).max() < 1e-5

    def test_coriolis_passivity_skew_symmetry(self):
        q = RNG.uniform(-0.8, 0.8, 6)
        qd = RNG.uniform(-0.5, 0.5, 6)
        C = CHAIN._coriolis_for_test(q, qd) if hasattr(
            CHAIN, "_coriolis_for_test") else None
        from robotics.dynamics.rigid_body.coriolis_matrix import (
            coriolis_matrix,
            mass_matrix_derivatives,
        )
        C = coriolis_matrix(CHAIN, q, qd)
        dM = mass_matrix_derivatives(CHAIN, q, eps=1e-5)
        Mdot = sum(dM[k] * qd[k] for k in range(6))
        S = Mdot - 2 * C
        assert np.abs(S + S.T).max() < 1e-6

    def test_inverse_forward_roundtrip(self):
        q = RNG.uniform(-0.5, 0.5, 6)
        qd = RNG.uniform(-0.3, 0.3, 6)
        qdd = RNG.uniform(-1, 1, 6)
        tau = CHAIN.inverse_dynamics(q, qd, qdd)
        qdd_back = CHAIN.forward_dynamics(q, qd, tau)
        assert np.abs(qdd - qdd_back).max() < 1e-10

    def test_dynamic_torque_required_consistent(self):
        q = RNG.uniform(-0.5, 0.5, 6)
        qd = RNG.uniform(-0.3, 0.3, 6)
        qdd = RNG.uniform(-1, 1, 6)
        assert np.allclose(dynamic_torque_required(CHAIN, q, qd, qdd),
                           CHAIN.inverse_dynamics(q, qd, qdd), atol=1e-10)


class TestRigidBody:
    def test_box_inertia_trace_positive(self):
        I = inertia_tensor_box(4.0, (0.2, 0.3, 0.1))
        assert np.all(np.diag(I) > 0)

    def test_parallel_axis_increases_inertia(self):
        I = inertia_tensor_box(2.0, (0.1, 0.1, 0.1))
        I_off = parallel_axis(I, 2.0, [0.5, 0.0, 0.0])
        assert I_off[0, 0] == pytest.approx(I[0, 0])
        assert I_off[1, 1] > I[1, 1]

    def test_euler_equations_steady_spin(self):
        omega = np.array([0.0, 0.0, 10.0])
        omega_dot = euler_equations([0.1, 0.2, 0.3], omega,
                                    np.zeros(3))
        assert np.abs(omega_dot).max() < 1e-12  # spin about a principal axis


class TestFriction:
    def test_coulomb_viscous_monotone(self):
        model = CoulombViscous(coulomb=0.5, static=0.8, viscous=0.1)
        speeds = np.linspace(0.1, 2.0, 30)
        torques = [model.torque(v) for v in speeds]
        assert np.all(np.diff(torques) > 0)

    def test_smooth_sign_zero_crossing(self):
        model = CoulombViscous(coulomb=0.5, static=0.5, viscous=0.0,
                               smooth_eps=0.01)
        assert model.torque(0.0) == pytest.approx(0.0, abs=1e-9)
        assert model.torque(-1.0) < 0 < model.torque(1.0)

    def test_identification_recovers_parameters(self):
        truth = CoulombViscous(coulomb=0.4, static=0.4, viscous=0.12)
        v = np.linspace(0.05, 2.0, 40)
        tau = np.array([truth.torque(x) for x in v])
        Fc, Fv, rmse, r2 = estimate_friction_parameters(v, tau)
        assert Fc == pytest.approx(0.4, abs=1e-6)
        assert Fv == pytest.approx(0.12, abs=1e-6)
        assert r2 > 0.999

    def test_rolling_resistance_opposes_motion(self):
        rr = RollingResistance(crr=0.02)
        assert rr.force(100.0, 1.0) < 0
        assert rr.force(100.0, -1.0) > 0
        assert rr.force(100.0, 0.0) == 0.0

    def test_identify_friction_ls(self):
        Fc, Fv, rmse = identify_friction_ls([0.5, 1.0, 1.5],
                                            [0.5, 0.6, 0.7])
        assert rmse < 1e-9 and Fc == pytest.approx(0.4) and             Fv == pytest.approx(0.2)


class TestWrenches:
    def test_compose_wrenches_equilibrium(self):
        entries = [([0, 0, 10], [0, 0, 0], [0.5, 0, 0]),
                   ([0, 0, -10], [0, 0, 0], [0.5, 0, 0])]
        F, M = compose_wrenches(entries)
        assert np.abs(F).max() < 1e-12 and np.abs(M).max() < 1e-12

    def test_wheel_loads_sum_to_weight(self):
        w = wheel_load_distribution(THUNDERS_OMNI_BASE,
                                    com_offset=(0.03, -0.02))
        assert w.sum() == pytest.approx(THUNDERS_OMNI_BASE.mass * 9.81,
                                        rel=1e-9)
        assert np.all(w > 0)


class TestMotors:
    def test_dc_steady_state_matches_simulation(self):
        motor = DCMotor()
        _, _, speeds = motor.simulate(12.0, 3.0, dt=1e-3)
        assert speeds[-1] == pytest.approx(motor.steady_state_speed(12.0),
                                           rel=1e-4)

    def test_dc_torque_speed_curve_endpoints(self):
        motor = DCMotor()
        V = 12.0
        assert motor.torque_speed_curve(V, np.array([0.0]))[0] == \
            pytest.approx(motor.stall_torque(V))
        assert motor.torque_speed_curve(V, np.array([motor.no_load_speed(V)]))[0] \
            == pytest.approx(0.0, abs=1e-9)

    def test_servo_reaches_command(self):
        servo = ServoMotorModel(omega_n=20.0, zeta=1.0)
        angles = servo.simulate([1.0] * 400, 0.002)
        assert angles[-1] == pytest.approx(1.0, abs=0.01)

    def test_stepper_geometry(self):
        st = StepperMotor(step_angle_deg=1.8)
        steps = st.steps_for_angle(np.pi / 2)
        assert steps == 50
        assert st.angle_after(steps) == pytest.approx(np.pi / 2, abs=1e-9)
        assert st.can_execute(500, st.holding_torque * 0.5)

    def test_gearbox_and_reflected_inertia(self):
        torque, speed = gearbox_output(1.0, 100.0, 5.0, efficiency=1.0)
        assert torque == pytest.approx(5.0) and speed == pytest.approx(20.0)
        assert reflected_inertia(2.0, 5.0) == pytest.approx(0.08)

    def test_required_motor_torque_terms(self):
        tau = required_motor_torque(load_inertia=1.0, angular_accel=2.0,
                                    load_torque=0.0, ratio=1.0,
                                    efficiency=1.0)
        assert tau == pytest.approx(2.0)

    def test_thermal_check(self):
        ok, rms, margin = thermal_check(np.array([1.0, 1.0, 1.0]), 0.01,
                                        continuous_rating=1.1)
        assert ok and margin > 0
        ok2, _, _ = thermal_check(np.array([2.0]), 0.01,
                                  continuous_rating=1.0)
        assert not ok2


class TestIdentification:
    def test_first_order_fit_recovers(self):
        t = np.linspace(0, 4, 200)
        y = simulate_first_order(2.5, 0.6, 1.0, t)
        K, tau = fit_first_order(t, y, 1.0)
        assert K == pytest.approx(2.5, abs=0.05)
        assert tau == pytest.approx(0.6, abs=0.05)

    def test_step_response_metrics(self):
        t = np.linspace(0, 5, 250)
        y = simulate_first_order(1.0, 0.8, 1.0, t)
        final, rise, settling, overshoot = step_response_metrics(t, y)
        assert final == pytest.approx(1.0, abs=0.02)
        assert overshoot == pytest.approx(0.0, abs=1e-6)

    def test_inertia_estimation(self):
        acc = np.linspace(0.5, 3.0, 25)
        tau = 2.0 * acc          # J = 2
        assert estimate_inertia(acc, tau) == pytest.approx(2.0, rel=1e-6)

    def test_wheel_drive_torque_positive(self):
        tau = wheel_drive_torque(THUNDERS_OMNI_BASE, linear_accel=1.0,
                                 speed=0.5)
        assert tau > 0
