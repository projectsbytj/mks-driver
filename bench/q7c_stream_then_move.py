"""Follow-up to bench question 7: when does the move after a stream go wrong?

Repeats the q7 stream (one revolution out and back in 4 s), then sends one
ordinary move back to the start, either 0.2 s after the last streamed command
("soon", as q7 did) or after the motor has reported completion and is at rest
("settled"). Reports where that move ends.

    python -m bench.q7c_stream_then_move
"""

import sys
import time

from bench.q7_command_rate import stream
from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session
from mks_driver import motor as mks

# (mode, Hz, when the following move is sent)
CASES = (
    [("ack", 500, "soon")] * 3
    + [("ack", 500, "settled")] * 3
    + [("ack", 200, "soon")] * 3
    + [("ack", 100, "soon")] * 2
    + [("ack", 50, "soon")] * 2
)


def main() -> int:
    with bench_session("q7c_stream_then_move") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        for mode, hz, when in CASES:
            go_from_rest(s, s.start)
            stream(s, mode, hz)
            if when == "settled":
                s.wait_still(timeout_s=8.0)
                time.sleep(1.0)
            else:
                time.sleep(0.2)
            before = s.motor.read_encoder() - s.start
            unread = [f.payload[0] for f in s.motor.bus.drain(s.motor.can_id, mks.MOVE_ABS_AXIS)]
            sent = time.monotonic()
            s.move_abs(30, 100, s.start)
            done = s.motor.wait_done(mks.MOVE_ABS_AXIS, 10.0)
            took = time.monotonic() - sent
            s.wait_still()
            error = s.motor.read_encoder() - s.start
            verdict = "ok" if abs(error) <= 50 else "WRONG PLACE"
            print(f"{mode} {hz:4d} Hz, move sent {when:8}: was {before:+5d} from target, "
                  f"unread {unread[-3:]}, status {done} after {took:.2f} s, ends {error:+6d}  {verdict}")
        go_from_rest(s, s.start)
    return 0


if __name__ == "__main__":
    sys.exit(main())
