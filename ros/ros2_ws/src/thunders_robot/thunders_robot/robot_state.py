# Copyright 2024 Thunders Robotic Team
#
# Pure state-machine logic for the Thunders omni-drive robot.
# No ROS dependencies so the logic is unit-testable on a host.

"""Robot state model shared by the Thunders ROS 2 stack."""

from __future__ import annotations

import time
from enum import IntEnum


class RobotStatus(IntEnum):
    """Robot states, mirror of thunders_interfaces/msg/RobotState."""

    BOOT = 0
    IDLE = 1
    TELEOP = 2
    AUTONOMOUS = 3
    SAFE_STOP = 4
    FAULT = 5


class SafetyFlags:
    """Low 16 bits of the firmware fault word (safety_manager.h)."""

    TASK_TIMEOUT = 0x0001
    BATTERY_CRITICAL = 0x0002
    OVERCURRENT = 0x0004
    TILT = 0x0008
    OBSTACLE = 0x0010
    COMM_TIMEOUT = 0x0020
    IMU_TIMEOUT = 0x0040
    LIDAR_ERROR = 0x0080
    CAN_TIMEOUT = 0x0100
    MOTOR_STALL = 0x0200
    ESTOP_BUTTON = 0x0400
    WATCHDOG = 0x0800

    ALL = (
        TASK_TIMEOUT | BATTERY_CRITICAL | OVERCURRENT | TILT | OBSTACLE
        | COMM_TIMEOUT | IMU_TIMEOUT | LIDAR_ERROR | CAN_TIMEOUT
        | MOTOR_STALL | ESTOP_BUTTON | WATCHDOG
    )


# Allowed transitions: state -> set of states reachable from it.
TRANSITIONS: dict[RobotStatus, set] = {
    RobotStatus.BOOT: {RobotStatus.IDLE, RobotStatus.FAULT},
    RobotStatus.IDLE: {
        RobotStatus.TELEOP, RobotStatus.AUTONOMOUS,
        RobotStatus.SAFE_STOP, RobotStatus.FAULT,
    },
    RobotStatus.TELEOP: {
        RobotStatus.IDLE, RobotStatus.AUTONOMOUS,
        RobotStatus.SAFE_STOP, RobotStatus.FAULT,
    },
    RobotStatus.AUTONOMOUS: {
        RobotStatus.IDLE, RobotStatus.TELEOP,
        RobotStatus.SAFE_STOP, RobotStatus.FAULT,
    },
    RobotStatus.SAFE_STOP: {RobotStatus.IDLE, RobotStatus.FAULT},
    RobotStatus.FAULT: {RobotStatus.SAFE_STOP, RobotStatus.BOOT},
}

# Faults that make continued motion impossible until cleared.
HARD_FAULTS = (
    SafetyFlags.ESTOP_BUTTON
    | SafetyFlags.OVERCURRENT
    | SafetyFlags.WATCHDOG
)


class RobotState:
    """Track the robot state, its uptime and the latched fault bits."""

    def __init__(self):
        self._state = RobotStatus.BOOT
        self._fault_bits = 0
        self._estop = False
        self._entered_at = time.monotonic()

    # ------------------------------------------------------------------ #
    # State transitions
    # ------------------------------------------------------------------ #
    @property
    def state(self) -> RobotStatus:
        return self._state

    @property
    def fault_bits(self) -> int:
        return self._fault_bits

    @property
    def estop(self) -> bool:
        return self._estop

    def state_uptime(self) -> float:
        """Seconds spent in the current state."""
        return time.monotonic() - self._entered_at

    def can_transition(self, target: RobotStatus) -> bool:
        """True when the requested transition is legal."""
        return target in TRANSITIONS[self._state]

    def transition(self, target: RobotStatus) -> bool:
        """Apply a transition if it is legal. Returns success."""
        if not self.can_transition(target):
            return False
        self._state = target
        self._entered_at = time.monotonic()
        return True

    # ------------------------------------------------------------------ #
    # Fault handling
    # ------------------------------------------------------------------ #
    def report_faults(self, fault_bits: int) -> None:
        """Latch new fault bits and drop into SAFE_STOP while any is active.

        Called from robot_node whenever MotorStatus.fault_bits or
        SensorStatus.fault_bits arrives from the firmware.
        """
        self._fault_bits |= fault_bits & SafetyFlags.ALL
        if self._fault_bits and self._state in (
            RobotStatus.IDLE, RobotStatus.TELEOP, RobotStatus.AUTONOMOUS,
        ):
            self.transition(RobotStatus.SAFE_STOP)
        if self._fault_bits & HARD_FAULTS and self._state != RobotStatus.FAULT:
            self.transition(RobotStatus.FAULT)

    def clear_faults(self) -> bool:
        """Clear latched faults and recover to IDLE. Only legal when the
        firmware reports no active faults."""
        if fault_bits_to_flags(self._fault_bits & HARD_FAULTS):
            return False  # hard faults need a firmware reset, not just a clear
        self._fault_bits = 0
        self._estop = False
        if self._state in (RobotStatus.SAFE_STOP, RobotStatus.FAULT):
            self._state = RobotStatus.IDLE
            self._entered_at = time.monotonic()
        return True

    def press_estop(self) -> bool:
        """Latch the emergency stop; valid from any running state."""
        self._estop = True
        self._fault_bits |= SafetyFlags.ESTOP_BUTTON
        if self._state in (
            RobotStatus.IDLE, RobotStatus.TELEOP, RobotStatus.AUTONOMOUS,
        ):
            self.transition(RobotStatus.FAULT)
        return True

    # ------------------------------------------------------------------ #
    # Command gating
    # ------------------------------------------------------------------ #
    def velocity_allowed(self) -> bool:
        """True when body-velocity commands may reach the motors."""
        if self._estop or self._fault_bits:
            return False
        return self._state in (RobotStatus.TELEOP, RobotStatus.AUTONOMOUS)


def fault_bits_to_flags(fault_bits: int) -> list[str]:
    """Return human readable names for the latched fault bits."""
    names = [
        ("TASK_TIMEOUT", SafetyFlags.TASK_TIMEOUT),
        ("BATTERY_CRITICAL", SafetyFlags.BATTERY_CRITICAL),
        ("OVERCURRENT", SafetyFlags.OVERCURRENT),
        ("TILT", SafetyFlags.TILT),
        ("OBSTACLE", SafetyFlags.OBSTACLE),
        ("COMM_TIMEOUT", SafetyFlags.COMM_TIMEOUT),
        ("IMU_TIMEOUT", SafetyFlags.IMU_TIMEOUT),
        ("LIDAR_ERROR", SafetyFlags.LIDAR_ERROR),
        ("CAN_TIMEOUT", SafetyFlags.CAN_TIMEOUT),
        ("MOTOR_STALL", SafetyFlags.MOTOR_STALL),
        ("ESTOP_BUTTON", SafetyFlags.ESTOP_BUTTON),
        ("WATCHDOG", SafetyFlags.WATCHDOG),
    ]
    return [name for name, bit in names if fault_bits & bit]
