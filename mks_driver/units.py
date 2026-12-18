"""Optional unit conversions. The driver itself never calls these.

No gear ratios here: everything is at the motor shaft.
"""

import math

COUNTS_PER_REV = 16384  # motor encoder counts per motor revolution (0x4000)


def counts_to_degrees(counts: int) -> float:
    return counts * 360.0 / COUNTS_PER_REV


def degrees_to_counts(degrees: float) -> int:
    """Round to the nearest count."""
    return round(degrees * COUNTS_PER_REV / 360.0)


def rpm_to_rad_per_s(rpm: float) -> float:
    return rpm * 2.0 * math.pi / 60.0


def rad_per_s_to_rpm(rad_per_s: float) -> float:
    return rad_per_s * 60.0 / (2.0 * math.pi)
