"""Bench limits. Every bench script sends motion through these checks.

The limits protect the rig while the motor's behaviour is still being measured.
They are deliberately not part of the driver, which accepts the motor's full
range.
"""

from __future__ import annotations

MAX_SPEED = 300
MIN_ACC, MAX_ACC = 1, 100  # larger = harsher; 0 would mean no ramp at all
WINDOW_COUNTS = 32768  # +/-2 motor revolutions around the start position
MAX_SPEED_RUN_S = 3.0
MAX_HOME_SPEED = 60


class LimitError(ValueError):
    """A bench script asked for something outside the bench limits."""


def check_speed_acc(speed: int, acc: int) -> None:
    if not 0 < speed <= MAX_SPEED:
        raise LimitError(f"speed {speed} is outside 1..{MAX_SPEED}")
    if not MIN_ACC <= acc <= MAX_ACC:
        raise LimitError(f"acc {acc} is outside {MIN_ACC}..{MAX_ACC}")


def check_target(start: int, target: int) -> None:
    if abs(target - start) > WINDOW_COUNTS:
        raise LimitError(
            f"target {target} is more than {WINDOW_COUNTS} counts from the start {start}"
        )


def check_stop_acc(acc: int) -> None:
    """A stop may use acc 0 (immediate), unlike a move."""
    if not 0 <= acc <= MAX_ACC:
        raise LimitError(f"stop acc {acc} is outside 0..{MAX_ACC}")


def check_run_time(seconds: float) -> None:
    if not 0 < seconds <= MAX_SPEED_RUN_S:
        raise LimitError(f"run time {seconds} s is outside 0..{MAX_SPEED_RUN_S} s")


def inside_window(start: int, position: int) -> bool:
    return abs(position - start) <= WINDOW_COUNTS
