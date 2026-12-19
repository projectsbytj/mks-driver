"""Question 7, root cause: a reversing command followed by a short train.

q7i showed that a reversing command plus ONE later command is harmless. In the
streams, commands keep arriving every 2 ms while the motor brakes, stops and
starts in the new direction. This script sends just that, with no long stream:

    A      move to start + 20000 at `speed`, and let it reach full speed
    train  for `train_ms`, one command every `period` ms. The first has its
           target 2000 counts behind the motor (it must reverse); each later
           one is 30 counts further back, so every command has its own target.

Nothing else is sent. A healthy motor ends at the last command's target. If it
ends at an earlier command's target, it ran that command again, and the end
point tells which one.

    python -m bench.q7j_reverse_train [speed] [repeats] [train ms] [period ms ...]
"""

import sys
import time

from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session
from mks_driver import motor as mks

ACC = 100
BACK, STEP = 2000, 30


def main() -> int:
    speed = int(sys.argv[1]) if len(sys.argv) > 1 else 50
    repeats = int(sys.argv[2]) if len(sys.argv) > 2 else 5
    train_ms = float(sys.argv[3]) if len(sys.argv) > 3 else 600
    periods = [float(p) for p in sys.argv[4:]] or [2, 3, 4, 5, 10]
    with bench_session("q7j_reverse_train") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        for period in periods:
            wrong = 0
            for _ in range(repeats):
                go_from_rest(s, s.start)
                s.move_abs(speed, ACC, s.start + 20000)                       # A
                time.sleep(0.8)
                here = m.read_encoder() - s.start
                first = here - BACK
                sent = []  # (time after the first train command, target)
                t0 = time.monotonic()
                n = 0
                while n * period <= train_ms:
                    delay = t0 + n * period / 1e3 - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                    target = first - n * STEP
                    sent.append((time.monotonic() - t0, target))
                    # Sent without reading replies, so the timing is exact.
                    s.send_move_abs(speed, ACC, s.start + target)
                    n += 1
                trail = []
                while time.monotonic() < t0 + train_ms / 1e3 + 3.0:
                    trail.append((time.monotonic() - t0, m.read_encoder() - s.start))
                    time.sleep(0.02)
                s.wait_still(timeout_s=8.0)
                replies = [f.payload[0] for f in m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)]
                end = m.read_encoder() - s.start
                last = sent[-1][1]
                turn_t, turn_p = max(trail, key=lambda row: row[1])
                if abs(end - last) < 15:
                    verdict = "ok"
                else:
                    wrong += 1
                    index = min(range(len(sent)), key=lambda i: abs(sent[i][1] - end))
                    verdict = (f"RAN COMMAND {index} AGAIN (sent {sent[index][0] * 1e3:.0f} ms into the "
                               f"train, target {sent[index][1]:+d})")
                print(f"period {period:4.1f} ms, {len(sent)} commands, acks {replies.count(1)}, "
                      f"completions {replies.count(2)}: last target {last:+6d}, ends {end:+6d}  {verdict}",
                      flush=True)
            print(f"period {period} ms: {wrong} of {repeats} wrong\n", flush=True)
        go_from_rest(s, s.start)
    return 0


if __name__ == "__main__":
    sys.exit(main())
