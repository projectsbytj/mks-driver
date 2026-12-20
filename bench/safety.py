"""Bench limits. Every bench script sends motion through these checks.

The limits protect the rig while the motor's behaviour is still being measured.
They are deliberately not part of the driver, which accepts the motor's full
range.

BENCH is the default set, used by every script that does not say otherwise.
A script that needs more passes its own Limits to bench_session(), so a wider
range is always a visible, per-script decision and never a changed default.
"""

from __future__ import annotations

from dataclasses import dataclass

MAX_HOME_SPEED = 60
PROTOCOL_MAX_SPEED = 3000  # the largest speed the motor's commands can carry


@dataclass(frozen=True)
class Limits:
    """One set of limits.

    Attributes:
        max_speed: largest speed value (the motor's unit, about RPM).
        min_acc, max_acc: allowed acc for moves. Larger = harsher; 0 would mean
            no ramp at all, so it is only ever allowed in a stop.
        window_counts: how far the motor may be from the session's start
            position, in motor encoder counts. Checked for position targets,
            and by the watchdog during speed mode.
        max_speed_run_s: longest single speed-mode run.
        lowest, highest: absolute encoder counts the motor must stay between,
            for a rig with mechanical end stops. None = no such bound. They
            apply on top of window_counts.
    """

    max_speed: int = 300
    min_acc: int = 1
    max_acc: int = 100
    window_counts: int = 32768  # +/-2 motor revolutions
    max_speed_run_s: float = 3.0
    lowest: int | None = None
    highest: int | None = None


BENCH = Limits()


class LimitError(ValueError):
    """A bench script asked for something outside its limits."""


def check_speed_acc(speed: int, acc: int, limits: Limits = BENCH) -> None:
    if not 0 < speed <= limits.max_speed:
        raise LimitError(f"speed {speed} is outside 1..{limits.max_speed}")
    if not limits.min_acc <= acc <= limits.max_acc:
        raise LimitError(f"acc {acc} is outside {limits.min_acc}..{limits.max_acc}")


def check_target(start: int, target: int, limits: Limits = BENCH) -> None:
    if abs(target - start) > limits.window_counts:
        raise LimitError(
            f"target {target} is more than {limits.window_counts} counts from the start {start}"
        )
    if not _inside_range(target, limits):
        raise LimitError(f"target {target} is outside {limits.lowest}..{limits.highest}")


def check_stop_acc(acc: int, limits: Limits = BENCH) -> None:
    """A stop may use acc 0 (immediate), unlike a move."""
    if not 0 <= acc <= limits.max_acc:
        raise LimitError(f"stop acc {acc} is outside 0..{limits.max_acc}")


def check_run_time(seconds: float, limits: Limits = BENCH) -> None:
    if not 0 < seconds <= limits.max_speed_run_s:
        raise LimitError(f"run time {seconds} s is outside 0..{limits.max_speed_run_s} s")


def inside_window(start: int, position: int, limits: Limits = BENCH) -> bool:
    return abs(position - start) <= limits.window_counts and _inside_range(position, limits)


def _inside_range(position: int, limits: Limits) -> bool:
    if limits.lowest is not None and position < limits.lowest:
        return False
    return limits.highest is None or position <= limits.highest
