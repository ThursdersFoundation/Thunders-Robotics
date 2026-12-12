#!/usr/bin/env python3
# Copyright 2024 Thunders Robotic Team
#
# Unit tests for the Thunders robot state machine (host-runnable, no ROS
# required) plus a ROS smoke test that is skipped when rclpy is unavailable.

"""Tests for thunders_robot: state machine logic and node wiring."""

import unittest

from thunders_robot.robot_state import (
    RobotState,
    RobotStatus,
    SafetyFlags,
    TRANSITIONS,
    fault_bits_to_flags,
)

try:
    import rclpy  # noqa: F401
    HAVE_RCLPY = True
except ImportError:
    HAVE_RCLPY = False


class TestTransitionTable(unittest.TestCase):
    """Every state must have a complete, safe transition set."""

    def test_boot_only_goes_to_idle_or_fault(self):
        self.assertEqual(
            TRANSITIONS[RobotStatus.BOOT],
            {RobotStatus.IDLE, RobotStatus.FAULT})

    def test_no_transition_from_fault_directly_to_teleop(self):
        self.assertNotIn(RobotStatus.TELEOP, TRANSITIONS[RobotStatus.FAULT])

    def test_all_states_have_transitions(self):
        for state in RobotStatus:
            self.assertTrue(TRANSITIONS[state], f"missing transitions for {state}")


class TestRobotState(unittest.TestCase):
    def setUp(self):
        self.rs = RobotState()

    def test_starts_in_boot(self):
        self.assertEqual(self.rs.state, RobotStatus.BOOT)
        self.assertFalse(self.rs.velocity_allowed())

    def test_boot_to_idle_to_teleop_allows_velocity(self):
        self.assertTrue(self.rs.transition(RobotStatus.IDLE))
        self.assertFalse(self.rs.velocity_allowed())
        self.assertTrue(self.rs.transition(RobotStatus.TELEOP))
        self.assertTrue(self.rs.velocity_allowed())

    def test_illegal_transition_rejected(self):
        self.assertFalse(self.rs.transition(RobotStatus.AUTONOMOUS))
        self.assertEqual(self.rs.state, RobotStatus.BOOT)

    def test_fault_latches_safe_stop(self):
        self.rs.transition(RobotStatus.IDLE)
        self.rs.transition(RobotStatus.TELEOP)
        self.rs.report_faults(SafetyFlags.LIDAR_ERROR)
        self.assertEqual(self.rs.state, RobotStatus.SAFE_STOP)
        self.assertFalse(self.rs.velocity_allowed())

    def test_hard_fault_raises_fault_state(self):
        self.rs.transition(RobotStatus.IDLE)
        self.rs.transition(RobotStatus.TELEOP)
        self.rs.report_faults(SafetyFlags.ESTOP_BUTTON)
        self.assertEqual(self.rs.state, RobotStatus.FAULT)

    def test_soft_fault_can_be_cleared(self):
        self.rs.transition(RobotStatus.IDLE)
        self.rs.transition(RobotStatus.TELEOP)
        self.rs.report_faults(SafetyFlags.LIDAR_ERROR)
        self.assertTrue(self.rs.clear_faults())
        self.assertEqual(self.rs.state, RobotStatus.IDLE)
        self.assertTrue(self.rs.velocity_allowed() is False)  # back to IDLE

    def test_hard_fault_blocks_clear(self):
        self.rs.report_faults(SafetyFlags.WATCHDOG)
        self.assertFalse(self.rs.clear_faults())

    def test_estop_gating(self):
        self.rs.transition(RobotStatus.IDLE)
        self.rs.transition(RobotStatus.TELEOP)
        self.rs.press_estop()
        self.assertFalse(self.rs.velocity_allowed())
        self.assertTrue(self.rs.estop)

    def test_fault_names_roundtrip(self):
        self.rs.report_faults(
            SafetyFlags.BATTERY_CRITICAL | SafetyFlags.OBSTACLE)
        names = fault_bits_to_flags(self.rs.fault_bits)
        self.assertEqual(names, ["BATTERY_CRITICAL", "OBSTACLE"])

    def test_state_uptime_monotonic(self):
        self.assertGreaterEqual(self.rs.state_uptime(), 0.0)


@unittest.skipUnless(HAVE_RCLPY, "rclpy not available on the host")
class TestRobotNodeSmoke(unittest.TestCase):
    def test_node_constructs(self):
        import rclpy
        from thunders_robot.robot_node import RobotNode

        rclpy.init()
        try:
            node = RobotNode()
            self.assertEqual(node.get_name(), "robot_node")
            node.destroy_node()
        finally:
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
