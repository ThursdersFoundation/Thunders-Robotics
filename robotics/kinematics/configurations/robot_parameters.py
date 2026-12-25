"""Physical parameters of the Thunders robots (SI units).

Two platforms are defined here and reused across kinematics, dynamics,
navigation and control modules:

* ``OmniBaseParams``  - the 4-wheel omni-drive mobile base (matches the
  firmware ``config.h`` geometry and the ROS ``thunders_description``).
* ``ArmLink`` / ``thunders_arm_6dof`` - a 6-DoF arm with a spherical wrist,
  described with standard DH parameters plus mass properties for dynamics.
* ``DiffDriveParams`` - a simple differential-drive configuration used by
  the localization examples.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class OmniBaseParams:
    """4-wheel omni base: rollers mounted at wheel_angles_deg around the centre."""

    wheel_radius: float = 0.05       # m
    base_radius: float = 0.185       # m, distance centre -> wheel plane
    wheel_angles_deg: tuple = (45.0, 135.0, 225.0, 315.0)
    max_wheel_speed: float = 20.0    # rad/s
    mass: float = 18.0               # kg total

    @property
    def wheel_angles_rad(self):
        return np.deg2rad(np.asarray(self.wheel_angles_deg, dtype=float))

    @property
    def wheel_unit_vectors(self):
        """Unit vector of each wheel drive direction in the base frame (4x2)."""
        angles = self.wheel_angles_rad
        return np.column_stack([np.cos(angles), np.sin(angles)])

    @property
    def n_wheels(self):
        return len(self.wheel_angles_deg)


@dataclass(frozen=True)
class DiffDriveParams:
    """Differential-drive platform parameters."""

    wheel_radius: float = 0.06       # m
    wheel_base: float = 0.30         # m, distance between wheel contacts
    max_wheel_speed: float = 15.0    # rad/s

    @property
    def max_linear_speed(self):
        return self.wheel_radius * self.max_wheel_speed

    @property
    def max_angular_speed(self):
        return 2.0 * self.wheel_radius * self.max_wheel_speed / self.wheel_base


@dataclass(frozen=True)
class ArmLink:
    """One standard-DH link with mass properties.

    ``theta_offset`` is added to the joint variable inside forward kinematics,
    so q = 0 is a meaningful "home" pose.
    """

    a: float                 # link length (m)
    alpha: float             # link twist (rad)
    d: float                 # link offset (m)
    theta_offset: float = 0.0
    mass: float = 1.0        # kg
    com: tuple = (0.0, 0.0, 0.0)          # centre of mass in the link frame
    inertia: tuple = (0.01, 0.01, 0.01)   # diagonal inertia about COM (kg m^2)

    @property
    def dh(self):
        """(a, alpha, d, theta_offset) tuple used by forward_kinematics."""
        return (self.a, self.alpha, self.d, self.theta_offset)


def thunders_arm_6dof():
    """The Thunders 6-DoF arm: anthropomorphic arm + spherical wrist.

    DH structure (standard DH): base yaw (alpha=+90 deg), shoulder and elbow
    in a vertical plane, then a roll-pitch-roll spherical wrist with
    alpha4=+90 deg / alpha5=-90 deg so axes 4-5-6 intersect at one point
    (d4 = d5 = 0) - this is what ``analytical_ik`` exploits.
    """
    half_pi = np.pi / 2.0
    return [
        ArmLink(a=0.00, alpha=half_pi, d=0.15, theta_offset=0.0,
                mass=2.4, com=(0.0, 0.0, 0.06), inertia=(0.012, 0.012, 0.006)),
        ArmLink(a=0.35, alpha=0.0, d=0.00, theta_offset=half_pi,
                mass=4.2, com=(0.175, 0.0, 0.0), inertia=(0.060, 0.300, 0.300)),
        ArmLink(a=0.30, alpha=0.0, d=0.00, theta_offset=0.0,
                mass=2.8, com=(0.150, 0.0, 0.0), inertia=(0.030, 0.140, 0.140)),
        ArmLink(a=0.00, alpha=half_pi, d=0.00, theta_offset=0.0,
                mass=1.2, com=(0.0, 0.0, 0.03), inertia=(0.006, 0.006, 0.003)),
        ArmLink(a=0.00, alpha=-half_pi, d=0.00, theta_offset=0.0,
                mass=0.9, com=(0.0, 0.0, 0.02), inertia=(0.004, 0.004, 0.002)),
        ArmLink(a=0.00, alpha=0.0, d=0.10, theta_offset=0.0,
                mass=0.6, com=(0.0, 0.0, 0.05), inertia=(0.002, 0.002, 0.001)),
    ]


def thunders_arm_joint_limits():
    """Conservative per-joint limits (rad) matching the arm design."""
    lower = np.array([-np.pi, -1.9, -2.4, -np.pi, -1.6, -np.pi])
    upper = np.array([np.pi, 1.9, 2.4, np.pi, 1.6, np.pi])
    return lower, upper


THUNDERS_OMNI_BASE = OmniBaseParams()
THUNDERS_DIFF_DRIVE = DiffDriveParams()
