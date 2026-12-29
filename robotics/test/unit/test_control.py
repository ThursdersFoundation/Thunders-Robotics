"""Unit tests: PID, MPC, trajectory, adaptive, feedback, safety."""
import numpy as np
import pytest

from robotics.control.adaptive import GainScheduler, MRACFirstOrder
from robotics.control.feedback import (
    LuenbergerObserver,
    ackermann_poles,
    is_controllable,
    lqr_gain,
)
from robotics.control.feedback.lqr import solve_dare
from robotics.control.mpc import (
    BoxConstraints,
    LinearMPC,
    NonlinearMPC,
)
from robotics.control.pid import CascadePID, PID, VelocityPID
from robotics.control.safety import (
    ControlLimits,
    EmergencyStop,
    RateLimiter,
    sanitize_joint_command,
    validate_twist,
)
from robotics.control.trajectory import (
    MultiAxisTrajectory,
    TrajectoryGenerator,
    TrapezoidalProfile,
    TrajectoryTrackingController,
    cubic_coefficients,
    min_jerk,
    quintic_coefficients,
)


class TestPID:
    PLANT_TAU = 0.5

    def _simulate(self, pid, target=1.0, steps=800, dt=0.01):
        x = 0.0
        for _ in range(steps):
            u = pid.step(target, x, dt)
            x += dt * (-x + u) / self.PLANT_TAU
        return x

    def test_pid_converges_to_setpoint(self):
        pid = PID(kp=2.0, ki=1.0, kd=0.1)
        x = self._simulate(pid)
        assert x == pytest.approx(1.0, abs=0.05)

    def test_output_limits_respected(self):
        pid = PID(kp=50.0, ki=0.0, kd=0.0, output_limits=(-1.0, 1.0))
        u = pid.step(10.0, 0.0, 0.01)
        assert -1.0 <= u <= 1.0

    def test_back_calculation_limits_windup(self):
        pid_c = PID(kp=5, ki=8, kd=0, output_limits=(-1, 1),
                    anti_windup="clamping")
        pid_b = PID(kp=5, ki=8, kd=0, output_limits=(-1, 1),
                    anti_windup="back_calculation", kaw=2.0)
        for _ in range(200):
            pid_c.step(5.0, 0.0, 0.02)
            pid_b.step(5.0, 0.0, 0.02)
        # clamping freezes the integrator while saturated; back-calculation
        # keeps a bounded corrective integral instead of runaway windup
        assert abs(pid_c.integral) == pytest.approx(0.0)
        assert abs(pid_b.integral) < 5.0

    def test_velocity_pid_loop(self):
        vpid = VelocityPID(kp=1.5, ki=0.8, output_limits=(-10, 10))
        v = 0.0
        for _ in range(500):
            u = vpid.step(1.0, v, 0.01)
            v += 0.01 * (u - 0.5 * v) / 0.3
        assert v == pytest.approx(1.0, abs=0.05)

    def test_cascade_tracks_position(self):
        casc = CascadePID(kp_outer=2.0, ki_outer=0.5, kp_inner=4.0,
                          ki_inner=2.0, velocity_limits=(-2, 2),
                          effort_limits=(-10, 10))
        pos, vel = 0.0, 0.0
        for _ in range(1000):
            u = casc.step(1.0, pos, vel, 0.01)
            acc = (u - 0.5 * vel - 2.0 * pos) / 0.8
            vel += 0.01 * acc
            pos += 0.01 * vel
        assert pos == pytest.approx(1.0, abs=0.05)

    def test_invalid_anti_windup_raises(self):
        with pytest.raises(ValueError):
            PID(1, 0, 0, anti_windup="magic")


class TestMPC:
    def _double_integrator(self):
        dt = 0.1
        A = np.array([[1.0, dt], [0.0, 1.0]])
        B = np.array([[0.0], [dt]])
        return A, B

    def test_unconstrained_mpc_drives_state_to_zero(self):
        A, B = self._double_integrator()
        mpc = LinearMPC(A, B, np.diag([10.0, 1.0]), np.array([[0.1]]), 15)
        u0, U = mpc.compute_control([1.0, 0.0])
        states = mpc.rollout([1.0, 0.0], U)
        assert np.abs(states[-1]).max() < 0.25

    def test_constrained_solution_is_feasible(self):
        A, B = self._double_integrator()
        cons = BoxConstraints(-1.0, 1.0, 15)
        mpc = LinearMPC(A, B, np.diag([10.0, 1.0]), np.array([[0.1]]), 15,
                        constraints=cons)
        _, U = mpc.compute_control([1.0, 0.0])
        assert cons.is_feasible(U)

    def test_constraints_violation_metric(self):
        cons = BoxConstraints(-1.0, 1.0, 3)
        assert cons.violation([0.0, 0.0, 2.0]) == pytest.approx(1.0)
        assert cons.is_feasible([0.0, 0.0, 1.0])
        assert not cons.is_feasible([0.0, 0.0, 1.5])

    def test_nmpc_improves_cost(self):
        def f(x, u):
            th, w = x
            tau = float(np.asarray(u).ravel()[0])
            return np.array([th + 0.1 * w,
                             w + 0.1 * (-9.81 * np.sin(th) + tau)])

        nmpc = NonlinearMPC(f, 2, 1, np.diag([5.0, 0.5]),
                            np.array([[0.5]]), 10,
                            BoxConstraints(-3.0, 3.0, 10), iters=40)
        u_init = np.zeros(10)
        c0, _ = nmpc.rollout_cost([0.3, 0.0], u_init)
        u, cost = nmpc.compute_control([0.3, 0.0], u_init=u_init)
        assert cost <= c0 + 1e-9


class TestTrajectory:
    def test_quintic_boundary_conditions(self):
        coeffs = quintic_coefficients(0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 2.0)
        pos = sum(c * 2.0 ** i for i, c in enumerate(coeffs))
        assert pos == pytest.approx(2.0, abs=1e-9)

    def test_cubic_matches_velocities(self):
        coeffs = cubic_coefficients(0.0, 1.0, 1.0, 0.0, 1.0)
        v1 = sum(i * coeffs[i] * 1.0 ** (i - 1)
                 for i in range(1, len(coeffs)))
        assert v1 == pytest.approx(0.0, abs=1e-9)

    def test_min_jerk_endpoints(self):
        assert min_jerk(0, 1, 2.0, 0.0) == pytest.approx(0.0)
        assert min_jerk(0, 1, 2.0, 2.0) == pytest.approx(1.0)

    def test_trapezoidal_profile_endpoints(self):
        prof = TrapezoidalProfile(2.0, 1.0, 2.0)
        s, v, _ = prof.sample(prof.total_time)
        assert s == pytest.approx(2.0) and v == pytest.approx(0.0)
        _, v_mid, _ = prof.sample(prof.t_a + prof.t_flat / 2)
        assert v_mid == pytest.approx(prof.v_peak)

    def test_triangular_fallback(self):
        prof = TrapezoidalProfile(0.05, 1.0, 2.0)
        assert prof.shape == "triangular"
        s, v, _ = prof.sample(prof.total_time)
        assert s == pytest.approx(0.05) and v == pytest.approx(0.0)

    def test_generator_hits_waypoints(self):
        wp = np.array([[0.0, 0.0], [1.0, 1.0], [2.0, 0.5], [3.0, 1.5]])
        gen = TrajectoryGenerator(wp, v_max=1.0, a_max=1.0)
        pos, _, _ = gen.sample(gen.total_duration)
        assert np.allclose(pos, wp[-1], atol=1e-6)
        frames = MultiAxisTrajectory(gen, dt=0.05).frames()
        assert len(frames) > 10

    def test_tracking_controller_ff(self):
        ctrl = TrajectoryTrackingController(kp=2.0, kd=0.5, mass=1.0)
        u = ctrl.step(0.0, 0.0, 0.1, 0.5, ref_acc=1.0)
        expected = 2.0 * 0.1 + 0.5 * 0.5 + 1.0 * 1.0
        assert np.allclose(u, expected, atol=1e-12)


class TestAdaptive:
    def test_mrac_tracks_reference_model(self):
        mrac = MRACFirstOrder(a_m=2.0, gamma=0.3)
        a_p, b_p = 3.0, 1.5
        x = 0.0
        for _ in range(4000):
            u, _ = mrac.step(1.0, x, 0.005)
            x += 0.005 * (-a_p * x + b_p * u)
        assert mrac.recent_rms_error(100) < 0.01

    def test_gain_scheduler_interpolates(self):
        gs = GainScheduler()
        gs.add_schedule_point(0.0, [1.0, 10.0])
        gs.add_schedule_point(1.0, [3.0, 30.0])
        mid = gs.lookup(0.5)
        assert np.allclose(mid, [2.0, 20.0])
        assert np.allclose(gs.lookup(-1.0), [1.0, 10.0])   # clamp to ends


class TestFeedback:
    def test_controllability_check(self):
        A = np.array([[0.0, 1.0], [0.0, 0.0]])
        B = np.array([[0.0], [1.0]])
        assert is_controllable(A, B)
        B_bad = np.array([[1.0], [0.0]])
        assert not is_controllable(A, B_bad)

    def test_ackermann_places_poles(self):
        A = np.array([[0.0, 1.0], [0.0, 0.0]])
        B = np.array([[0.0], [1.0]])
        K = ackermann_poles(A, B, [-2.0, -3.0])
        eig = np.sort(np.linalg.eigvals(A - B @ K).real)
        assert np.allclose(eig, [-3.0, -2.0], atol=1e-8)

    def test_ackermann_rejects_uncontrollable(self):
        A = np.array([[0.0, 1.0], [0.0, 0.0]])
        B = np.array([[1.0], [0.0]])
        with pytest.raises(ValueError):
            ackermann_poles(A, B, [-1.0, -2.0])

    def test_dare_scalar_closed_form(self):
        q, r = 2.0, 3.0
        P = solve_dare(np.array([[1.0]]), np.array([[1.0]]),
                       np.array([[q]]), np.array([[r]]))
        expected = (q + np.sqrt(q * q + 4.0 * q * r)) / 2.0
        assert P[0, 0] == pytest.approx(expected, rel=1e-8)

    def test_discrete_lqr_stabilises(self):
        A = np.array([[1.0, 0.1], [0.0, 1.0]])
        B = np.array([[0.0], [0.1]])
        K = lqr_gain(A, B, np.diag([1.0, 0.5]), np.array([[1.0]]))
        assert np.all(np.abs(np.linalg.eigvals(A - B @ K)) < 1.0)

    def test_observer_error_decays(self):
        A = np.array([[1.0, 0.1], [0.0, 1.0]])
        B = np.array([[0.0], [0.1]])
        C = np.array([[1.0, 0.0]])
        obs = LuenbergerObserver(A, B, C, [-4.0, -5.0], dt=0.005,
                                 x0=[0.0, 0.0])
        x_true = np.array([0.5, -0.3])
        u = np.array([-1.0])
        err = None
        for _ in range(800):
            y = [float((C @ x_true)[0])]
            xh = obs.step(u, y)
            x_true = x_true + 0.005 * (A @ x_true + B @ u)
            err = float(np.linalg.norm(xh - x_true))
        assert err < 1e-3


class TestSafety:
    def test_validate_twist_clamps_and_reports(self):
        ok, v, w, reasons = validate_twist(2.0, 0.1, v_max=0.8,
                                           omega_max=1.5, prev_v=0.4,
                                           dt=0.1, a_max=1.2)
        assert ok
        assert v == pytest.approx(0.52)          # accel-limited from 0.4
        assert "linear speed clamped" in reasons

    def test_validate_twist_rejects_nan(self):
        ok, v, w, reasons = validate_twist(float("nan"), 0.0, 1.0, 1.0)
        assert not ok and v == 0.0 and w == 0.0
        assert "non-finite" in reasons[0]

    def test_emergency_stop_states(self):
        est = EmergencyStop(watchdog_timeout=0.5)
        assert est.gate(0.5, 0.1) == (0.5, 0.1)
        est.trigger("fault", hard=False)
        assert est.gate(0.5, 0.1) == (0.0, 0.0)
        assert est.release() == "NORMAL"
        est.trigger("motor fault", hard=True)
        assert est.release() == "HARD_STOP"      # latched
        assert est.reset() == "NORMAL"

    def test_watchdog_auto_stop(self):
        est = EmergencyStop(watchdog_timeout=0.05)
        est.update_watchdog(command_valid=False, now=0.0)
        assert est.update_watchdog(command_valid=False, now=1.0)
        assert est.is_active

    def test_rate_limiter_slew(self):
        rl = RateLimiter(1.0)
        vals = [rl.step(1.0, 0.1) for _ in range(4)]
        assert vals == pytest.approx([0.1, 0.2, 0.3, 0.4])

    def test_vector_rate_limit(self):
        from robotics.control.safety.control_limits import rate_limit_vector
        out = rate_limit_vector([0, 0], [3, 4], max_rate=10.0, dt=0.1)
        assert np.allclose(out, [0.6, 0.8])

    def test_joint_command_sanitiser(self):
        q = sanitize_joint_command([10.0], [0.0], lower=[-5.0], upper=[5.0],
                                   max_step=0.1)
        assert q[0] == pytest.approx(0.1)

    def test_control_limits_validation(self):
        with pytest.raises(ValueError):
            ControlLimits(v_max=-1.0)
