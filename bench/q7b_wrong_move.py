"""Follow-up to bench question 7: a replaced move that ends in the wrong place.

Seen in q7_command_rate_01: a 0xF5 command sent while the motor was crawling
toward its target (speed 3) made the motor run about half a revolution the other
way and then report "complete". This script tries to reproduce that.

Each case: from rest at start + offset, send command A toward the start, wait,
send command B toward the start, and see where the motor comes to rest.

    python -m bench.q7b_wrong_move
"""

import sys
import time

from bench.session import bench_session
from mks_driver import motor as mks

# name, offset (counts), list of (delay before sending in s, speed, acc)
CASES = [
    ("baseline: 30 then 30 mid-move", 2000, [(0, 30, 100), (0.15, 30, 100)]),
    ("crawl 3 then 30", 600, [(0, 3, 100), (0.2, 30, 100)]),
    ("crawl 3 then 30 (repeat)", 600, [(0, 3, 100), (0.2, 30, 100)]),
    ("crawl 3 then 30 (repeat)", 600, [(0, 3, 100), (0.2, 30, 100)]),
    ("crawl 3 then 3", 600, [(0, 3, 100), (0.2, 3, 100)]),
    ("crawl 3 then 60", 600, [(0, 3, 100), (0.2, 60, 100)]),
    ("10 then 30", 600, [(0, 10, 100), (0.1, 30, 100)]),
    ("crawl 3 then 30, acc 10", 600, [(0, 3, 10), (0.2, 30, 10)]),
    ("crawl 3 then 30, other direction", -600, [(0, 3, 100), (0.2, 30, 100)]),
    ("47, slow to 3, then 30", 3000, [(0, 47, 100), (0.15, 3, 100), (0.2, 30, 100)]),
    ("47, slow to 3, then 30 (repeat)", 3000, [(0, 47, 100), (0.15, 3, 100), (0.2, 30, 100)]),
    ("47, slow to 3, then 30, other direction", -3000, [(0, 47, 100), (0.15, 3, 100), (0.2, 30, 100)]),
]


def go_from_rest(s, target: int) -> None:
    """A plain move from rest. Raises if it does not end at the target."""
    s.wait_still()
    s.motor.bus.drain(s.motor.can_id, mks.MOVE_ABS_AXIS)
    s.move_abs(60, 10, target)
    s.motor.wait_done(mks.MOVE_ABS_AXIS, 15.0)
    s.wait_still()
    position = s.motor.read_encoder()
    if abs(position - target) > 50:
        raise RuntimeError(f"move from rest ended at {position}, not {target}")


def main() -> int:
    wrong = 0
    with bench_session("q7b_wrong_move") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        for name, offset, commands in CASES:
            go_from_rest(s, s.start + offset)
            for delay, speed, acc in commands:
                time.sleep(delay)
                at_send = s.encoder.latest().count
                s.send_move_abs(speed, acc, s.start)
            time.sleep(0.3)
            s.wait_still(timeout_s=8.0)
            time.sleep(0.3)
            statuses = [f.payload[0] for f in s.motor.bus.drain(s.motor.can_id, mks.MOVE_ABS_AXIS)]
            error = s.motor.read_encoder() - s.start
            verdict = "ok" if abs(error) <= 50 else "WRONG PLACE"
            wrong += verdict != "ok"
            print(f"{name:42} replies {statuses}  ends {error:+6d} counts from target  {verdict}")
        go_from_rest(s, s.start)
    print(f"{wrong} of {len(CASES)} cases ended in the wrong place")
    return 0


if __name__ == "__main__":
    sys.exit(main())
