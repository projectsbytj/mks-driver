"""Bench question 2, edge case: a new move sent just as the old one completes.

Repeats: move by 2048 counts, then after a delay that sweeps across the moment
of completion, move on to 4096 counts. Prints the order of TX and RX for each
delay, to show whether a completion (status 2) of the first move can arrive
after the second command was sent.

    python -m bench.q2_race
"""

import sys
import time

from bench.analyze import load_can_log
from bench.session import bench_session
from mks_driver import motor as mks


def main() -> int:
    marks = []
    with bench_session("q2_race") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        # Time one uninterrupted move first, to centre the sweep on its completion.
        sent = time.monotonic()
        s.move_abs(60, 10, s.start + 2048)
        s.motor.wait_done(mks.MOVE_ABS_AXIS, 5.0)
        duration = time.monotonic() - sent
        s.return_to_start()
        print(f"uninterrupted move takes {duration * 1000:.0f} ms")
        for step in range(-10, 11):
            delay = duration + step * 0.004
            begin = s.send_move_abs(60, 10, s.start + 2048)
            time.sleep(delay)
            s.send_move_abs(60, 10, s.start + 4096)
            s.wait_still(timeout_s=10.0)
            time.sleep(0.3)
            marks.append((step * 4, begin, time.monotonic_ns()))
            s.motor.bus.drain(s.motor.can_id, mks.MOVE_ABS_AXIS)
            s.return_to_start()
            time.sleep(0.2)
        stem = s.stem
    log = load_can_log(stem)
    for offset_ms, begin, end in marks:
        events = [
            ("TX" if f.tx else f"rx{f.data[1]}") + f"@{(f.ns - begin) / 1e6:.0f}"
            for f in log
            if begin <= f.ns <= end and f.data[0] == mks.MOVE_ABS_AXIS
        ]
        print(f"second move {offset_ms:+4d} ms from completion:  " + "  ".join(events))
    return 0


if __name__ == "__main__":
    sys.exit(main())
