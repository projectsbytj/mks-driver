"""Bench question 2: what does the motor reply when a move is replaced mid-way?

Each case starts a one-revolution move at speed 60, acc 10, sends something
else 0.4 s later, and prints every 0xF5 frame with its time. Replies are not
read by the driver here; they are taken from the frame log.

Cases:
    farther   new target beyond the old one, same direction
    reverse   new target behind the current position
    slower    same target, speed 30
    burst     five new targets 20 ms apart
    same      the identical command again

    python -m bench.q2_retarget
"""

import sys
import time

from bench.analyze import load_can_log
from bench.session import bench_session
from mks_driver import motor as mks
from mks_driver.units import COUNTS_PER_REV as REV


def main() -> int:
    marks = []
    with bench_session("q2_retarget") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        first = (60, 10, s.start + REV)
        cases = {
            "farther": [(60, 10, s.start + REV * 3 // 2)],
            "reverse": [(60, 10, s.start - REV // 4)],
            "slower": [(30, 10, s.start + REV)],
            "burst": [(60, 10, s.start + REV + 400 * i) for i in range(1, 6)],
            "same": [first],
        }
        for name, followers in cases.items():
            begin = s.send_move_abs(*first)
            time.sleep(0.4)
            for move in followers:
                s.send_move_abs(*move)
                time.sleep(0.02)
            s.wait_still(timeout_s=10.0)
            time.sleep(0.5)
            position = s.motor.read_encoder()
            marks.append((name, begin, time.monotonic_ns(), position - s.start, followers[-1][2] - s.start))
            s.motor.bus.drain(s.motor.can_id, mks.MOVE_ABS_AXIS)  # read from the log instead
            s.return_to_start()
            time.sleep(0.3)
        stem = s.stem
    log = load_can_log(stem)
    for name, begin, end, reached, wanted in marks:
        print(f"\n{name}: at rest {reached:+d} counts from the start (last target {wanted:+d})")
        for f in log:
            if begin <= f.ns <= end and f.data[0] == mks.MOVE_ABS_AXIS:
                what = f"TX move  {f.data.hex(' ')}" if f.tx else f"RX status {f.data[1]}"
                print(f"  {(f.ns - begin) / 1e6:8.1f} ms  {what}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
