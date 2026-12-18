"""Bench question 2, edge case: replies to a move that has no distance to cover.

At rest, sends a move to the last commanded target three times, then a move of
a single count, and prints the replies with their times.

    python -m bench.q2_zero_move
"""

import sys
import time

from bench.analyze import load_can_log
from bench.session import bench_session
from mks_driver import motor as mks


def main() -> int:
    with bench_session("q2_zero_move") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        target = s.start + 1024
        s.move_abs(60, 10, target)
        s.motor.wait_done(mks.MOVE_ABS_AXIS, 5.0)
        s.wait_still()
        begin = time.monotonic_ns()
        for goal in (target, target, target, target + 1, target + 1):
            s.send_move_abs(60, 10, goal)
            time.sleep(0.5)
        s.motor.bus.drain(s.motor.can_id, mks.MOVE_ABS_AXIS)
        s.return_to_start()
        stem = s.stem
    for f in load_can_log(stem):
        if f.ns >= begin and f.data[0] == mks.MOVE_ABS_AXIS:
            what = f"TX {f.data.hex(' ')}" if f.tx else f"   RX status {f.data[1]}"
            print(f"{(f.ns - begin) / 1e6:8.1f} ms  {what}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
