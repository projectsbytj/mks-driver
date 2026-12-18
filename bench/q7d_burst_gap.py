"""Follow-up to bench question 7: is it the gap between commands, or their number?

Each case: from rest, half a revolution from the start, send N acknowledged
0xF5 commands toward the start with a fixed gap, alternating the target by one
count (as a stream does). Then, 0.2 s later and still moving, send one ordinary
move to the start and see where the motor comes to rest.

    python -m bench.q7d_burst_gap
"""

import sys
import time

from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session
from mks_driver import motor as mks

OFFSET = 8192  # half a revolution: about 1.6 s at speed 20, so B arrives mid-move
# (number of commands, gap in ms)
CASES = [(1, 0), (5, 5), (50, 5), (5, 3), (50, 3), (5, 2), (50, 2), (200, 2), (5, 1.2), (50, 1.2), (200, 1.2), (2, 1.2), (2, 2)]


def main() -> int:
    with bench_session("q7d_burst_gap") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        for repeat in range(2):
            for count, gap_ms in CASES:
                go_from_rest(s, s.start + OFFSET)
                begin = time.monotonic()
                for i in range(count):
                    delay = begin + i * gap_ms / 1000 - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                    s.move_abs(20, 100, s.start + (i % 2), replace=True)
                time.sleep(0.2)
                before = s.motor.read_encoder() - s.start
                s.move_abs(30, 100, s.start, replace=True)
                s.motor.wait_done(mks.MOVE_ABS_AXIS, 10.0)
                s.wait_still()
                error = s.motor.read_encoder() - s.start
                verdict = "ok" if abs(error) <= 50 else "WRONG PLACE"
                print(f"{count:4d} commands, {gap_ms:3} ms apart: last move sent {before:+6d} from target, "
                      f"ends {error:+6d}  {verdict}")
        go_from_rest(s, s.start)
    return 0


if __name__ == "__main__":
    sys.exit(main())
