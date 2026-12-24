"""Unit conversion helpers and constants (SI inside the library)."""
from __future__ import annotations

import math

DEG2RAD = math.pi / 180.0
RAD2DEG = 180.0 / math.pi
G_ACCEL = 9.81  # m/s^2


def deg_to_rad(degrees):
    """Degrees -> radians."""
    return float(degrees) * DEG2RAD


def rad_to_deg(radians):
    """Radians -> degrees."""
    return float(radians) * RAD2DEG


def rpm_to_rad_s(rpm):
    """Revolutions per minute -> rad/s."""
    return float(rpm) * 2.0 * math.pi / 60.0


def rad_s_to_rpm(rad_s):
    """rad/s -> revolutions per minute."""
    return float(rad_s) * 60.0 / (2.0 * math.pi)


def mm_to_m(mm):
    """Millimetres -> metres."""
    return float(mm) / 1000.0


def m_to_mm(m):
    """Metres -> millimetres."""
    return float(m) * 1000.0


def g_to_kg(mass_g):
    """Grams -> kilograms."""
    return float(mass_g) / 1000.0


def wrap_deg(angle_deg):
    """Wrap an angle in degrees to (-180, 180]."""
    return float((angle_deg + 180.0) % 360.0 - 180.0)
