"""Follow-up to bench question 7: which property of a stream causes the wrong move?

Like q7c (stream, then one ordinary move 0.2 s later to the stream's final
target), with variations of the stream:

    full        out one revolution and back in 4 s (as in q7)
    half        out only, 2 s: no reversal
    const       full path, but every command carries speed 50

    python -m bench.q7e_stream_variants
"""

import math
import sys
import time

from bench.q7_command_rate import ACC, path
from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session
from mks_driver import motor as mks

CASES = (
    [("full", 500)] * 2 + [("half", 500)] * 3 + [("const", 500)] * 3
    + [("full", 300)] * 3 + [("full", 400)] * 3
)


def main() -> int:
    with bench_session("q7e_stream_variants") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        for kind, hz in CASES:
            go_from_rest(s, s.start)
            seconds = 2.0 if kind == "half" else 4.0
            begin = time.monotonic()
            for tick in range(int(seconds * hz) + 1):
                delay = begin + tick / hz - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                position, rpm = path(tick / hz)
                speed = 50 if kind == "const" else max(3, round(abs(rpm)) + 2)
                target = s.start + round(position)
                s.move_abs(speed, ACC, target, replace=True)
            time.sleep(0.2)
            before = s.motor.read_encoder() - target
            s.move_abs(30, ACC, target, replace=True)
            s.motor.wait_done(mks.MOVE_ABS_AXIS, 10.0)
            s.wait_still()
            error = s.motor.read_encoder() - target
            verdict = "ok" if abs(error) <= 50 else "WRONG PLACE"
            print(f"{kind:5} {hz} Hz: next move sent {before:+5d} from target, ends {error:+6d}  {verdict}")
        go_from_rest(s, s.start)
    return 0


if __name__ == "__main__":
    sys.exit(main())
