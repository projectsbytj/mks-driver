"""Question 7, root cause: a command that arrives while a move is completing.

Idea: the motor keeps a command when it arrives in the short time between a
move reaching its target and the motor reporting status 2 for it.

One trial, from rest at P:
    M1  move to P itself (no distance: the move is complete at once)
    M2  `gap` ms later: move to P + 3000
    M3  100 ms later, while M2 is running: move to P + 1500
Nothing else is sent. A healthy motor ends at P + 1500. A motor that kept M2
goes on to P + 3000 after finishing M3.

    python -m bench.q7k_arrival [repeats] [gap ms ...]
"""

import sys
import time

from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session
from mks_driver import motor as mks

SPEED, ACC = 30, 100


def main() -> int:
    repeats = int(sys.argv[1]) if len(sys.argv) > 1 else 2
    gaps = [float(g) for g in sys.argv[2:]] or [0.5, 1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 12, 20]
    wrong = 0
    with bench_session("q7k_arrival") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        for gap in gaps:
            for _ in range(repeats):
                go_from_rest(s, s.start)
                here = m.read_encoder()
                t1 = time.monotonic()
                s.send_move_abs(SPEED, ACC, here)                   # M1
                time.sleep(max(0.0, t1 + gap / 1e3 - time.monotonic()))
                t2 = time.monotonic()
                s.send_move_abs(SPEED, ACC, here + 3000)            # M2
                time.sleep(0.1)
                s.send_move_abs(SPEED, ACC, here + 1500)            # M3
                time.sleep(2.5)
                s.wait_still(timeout_s=8.0)
                replies = [f.payload[0] for f in m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)]
                end = m.read_encoder() - here
                ok = abs(end - 1500) < 30
                wrong += not ok
                print(f"M2 {(t2 - t1) * 1e3:5.2f} ms after M1: ends {end:+5d}; replies {replies}  "
                      f"{'ok' if ok else 'KEPT M2' if abs(end - 3000) < 30 else 'OTHER'}", flush=True)
        go_from_rest(s, s.start)
    print(f"{wrong} of {len(gaps) * repeats} did not end at the last target")
    return 0


if __name__ == "__main__":
    sys.exit(main())
