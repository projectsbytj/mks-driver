"""Question 7, root cause: a reversing command followed quickly by another one.

q7g with a speed offset of -3 made the fault repeatable: the command the motor
later repeats is the first one whose target lies BEHIND the moving motor, so
that it has to brake and turn round. This script tests that with three
commands and no stream:

    A  move to start + 20000 at `speed`, and let it reach full speed
    B  target = 2000 counts behind where the motor is now (it must reverse)
    C  `gap` ms after B: target = 6000 counts behind

Nothing else is sent. A healthy motor ends at C's target and stays there. If
it ends at B's target instead, it has run B again after finishing C.
"gap none" sends no C at all, as a check that B alone ends at B.

    python -m bench.q7i_reverse [speed] [repeats] [gap ms ...]
"""

import sys
import time

from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session
from mks_driver import motor as mks

ACC = 100
BACK_B, BACK_C = 2000, 6000


def main() -> int:
    speed = int(sys.argv[1]) if len(sys.argv) > 1 else 50
    repeats = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    gaps = sys.argv[3:] or ["2", "5", "10", "20", "50", "100", "300", "none"]
    wrong = 0
    total = 0
    with bench_session("q7i_reverse") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        for gap in gaps:
            for _ in range(repeats):
                go_from_rest(s, s.start)
                s.move_abs(speed, ACC, s.start + 20000)                       # A
                time.sleep(0.8)
                here = m.read_encoder() - s.start
                target_b, target_c = here - BACK_B, here - BACK_C
                t_b = time.monotonic()
                s.send_move_abs(speed, ACC, s.start + target_b)               # B
                t_c = None
                if gap != "none":
                    time.sleep(max(0.0, t_b + float(gap) / 1e3 - time.monotonic()))
                    t_c = time.monotonic()
                    s.send_move_abs(speed, ACC, s.start + target_c)           # C
                trail = []
                while time.monotonic() < t_b + 3.0:
                    trail.append((time.monotonic() - t_b, m.read_encoder() - s.start))
                    time.sleep(0.02)
                s.wait_still()
                replies = [f.payload[0] for f in m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)]
                end = m.read_encoder() - s.start
                lowest = min(p for _, p in trail)
                expected = target_b if gap == "none" else target_c
                total += 1
                if abs(end - expected) < 60:
                    verdict = "ok"
                elif abs(end - target_b) < 60:
                    verdict = "RAN B AGAIN"
                    wrong += 1
                else:
                    verdict = "OTHER"
                    wrong += 1
                sent = "no C" if t_c is None else f"C {(t_c - t_b) * 1e3:6.1f} ms after B"
                print(f"speed {speed}, {sent}: reversed at {max(p for _, p in trail) - here:+5d} past B's "
                      f"send point; B {target_b:+6d}, C {target_c:+6d}; lowest {lowest:+6d}; "
                      f"ends {end:+6d}; replies {replies}  {verdict}", flush=True)
        go_from_rest(s, s.start)
    print(f"{wrong} of {total} did not end at the last target")
    return 0


if __name__ == "__main__":
    sys.exit(main())
