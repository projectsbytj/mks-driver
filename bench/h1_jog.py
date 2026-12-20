"""Homing step 1: a 5 degree jog, to see which way "negative counts" turns.

The rig has a limit switch and only 270 degrees of travel, so the direction
must be known before homing. This moves the shaft a small, fixed distance,
holds for 5 s so it can be watched, and moves back.

    python -m bench.h1_jog [counts]      default -228 (5 degrees, negative)

Stops at once if the switch level on IN_1 changes during the jog.
"""

import sys
import time

from bench import safety
from bench.session import bench_session
from mks_driver import motor as mks

LIMITS = safety.Limits(max_speed=10, window_counts=700)  # 15 degrees at most


def _move_watching_switch(s, target: int, idle_level: int) -> None:
    s.move_abs(speed=10, acc=10, target=target)
    end = time.monotonic() + 5.0
    while not s.motor.bus.pending(s.motor.can_id, mks.MOVE_ABS_AXIS):
        if (s.motor.read_io() & 1) != idle_level:
            raise safety.LimitError("the switch changed level during the jog")
        if time.monotonic() > end:
            raise TimeoutError("the jog did not finish")
        time.sleep(0.005)
    s.motor.wait_done(mks.MOVE_ABS_AXIS, timeout_s=1.0)
    s.wait_still()


def main(counts: int = -228) -> int:
    with bench_session("h1_jog", LIMITS) as s:
        idle = s.motor.read_io() & 1
        before = s.positions()
        _move_watching_switch(s, s.start + counts, idle)
        there = s.positions()
        print(f"jogged {counts} counts: motor {before[0]} -> {there[0]}, "
              f"external {before[1]} -> {there[1]}, IN_1 = {s.motor.read_io() & 1}")
        time.sleep(5.0)  # time to see where it went
        _move_watching_switch(s, s.start, idle)
        print(f"back at {s.positions()[0]}")
    return 0


if __name__ == "__main__":
    sys.exit(main(*(int(a) for a in sys.argv[1:2])))
