"""Question 7, root cause: reproduce the repeated command with five commands.

The stream experiments (q7g) showed the motor braking at the moment it later
repeats, right where one command arrived late. The idea tested here: the fault
starts when the motor REACHES its current target while still running fast, and
new commands then arrive in quick succession while it is braking.

One trial, with no stream at all:
    A  move to start + 20000 at speed 50 and let it reach full speed
    B  new target only 200 counts ahead of where the motor is now
       (the motor arrives there, at speed, about 14 ms later)
    C  after d1 ms: new target start + 16000
    D  after d2 ms: new target start + 12000
Then nothing is sent. A healthy motor goes to 12000 (D, the last command) and
stays. A motor that has kept C goes on to 16000 afterwards.

    python -m bench.q7h_starve [d2 ms] [first d1] [last d1] [step] [repeats]
"""

import sys
import time

from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session
from mks_driver import motor as mks

SPEED, ACC = 50, 100
AHEAD = 200
TARGET_A, TARGET_C, TARGET_D = 20000, 16000, 12000


def main() -> int:
    arg = sys.argv[1:] + [None] * 5
    d2 = float(arg[0] or 2)
    first, last, step = float(arg[1] or 2), float(arg[2] or 30), float(arg[3] or 2)
    repeats = int(arg[4] or 1)
    delays = []
    d1 = first
    while d1 <= last + 1e-9:
        delays += [d1] * repeats
        d1 += step
    kept = 0
    with bench_session("q7h_starve") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        print(f"C sent d1 ms after B; D sent {d2} ms after C")
        for d1 in delays:
            go_from_rest(s, s.start)
            s.move_abs(SPEED, ACC, s.start + TARGET_A)                      # A
            time.sleep(0.6)
            here = m.read_encoder()
            t_b = time.monotonic()
            s.send_move_abs(SPEED, ACC, here + AHEAD)                       # B
            time.sleep(max(0.0, t_b + d1 / 1e3 - time.monotonic()))
            t_c = time.monotonic()
            s.send_move_abs(SPEED, ACC, s.start + TARGET_C)                 # C
            time.sleep(max(0.0, t_c + d2 / 1e3 - time.monotonic()))
            t_d = time.monotonic()
            s.send_move_abs(SPEED, ACC, s.start + TARGET_D)                 # D
            # Watch for 2 s: when it gets to D, and where it ends.
            trail = []
            while time.monotonic() < t_d + 2.0:
                trail.append((time.monotonic() - t_d, m.read_encoder() - s.start))
                time.sleep(0.02)
            s.wait_still()
            replies = [f.payload[0] for f in m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)]
            end = m.read_encoder() - s.start
            # First moment at rest near D's target, if any.
            at_d = next((t for t, p in trail if abs(p - TARGET_D) < 60), None)
            if abs(end - TARGET_D) < 60:
                verdict = "ok: stayed at D"
            elif abs(end - TARGET_C) < 60:
                verdict = "REPEATED C"
                kept += 1
            else:
                verdict = "OTHER"
                kept += 1
            print(f"d1 {(t_c - t_b) * 1e3:5.1f} ms, d2 {(t_d - t_c) * 1e3:4.1f} ms: B target was "
                  f"{here + AHEAD - s.start:+6d}; reached D after "
                  f"{'%.2f s' % at_d if at_d is not None else 'never'}; ends {end:+6d}; "
                  f"replies {replies}  {verdict}", flush=True)
        go_from_rest(s, s.start)
    print(f"{kept} of {len(delays)} did not stay at D")
    return 0


if __name__ == "__main__":
    sys.exit(main())
