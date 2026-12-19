"""Question 7, root cause: cut the failing stream down to the part that matters.

q7g with a speed offset of -3 fails about 5 times in 6, always repeating a
command from just after the turnaround. This script plays only a window of
that same stream, from path time `t0` to `t1` (the turnaround is at 1.6 s),
and then sends nothing more. A healthy motor ends at the last target sent. By
shrinking the window, the smallest piece of stream that still triggers the
fault can be found.

Options: t0 t1 [repeats] [hz] [offset] [scale] [thin]
    thin N   after the turnaround, send only every Nth command (default 1)

    python -m bench.q7l_window 1.2 2.0 6
"""

import json
import sys
import time

from bench.q7b_wrong_move import go_from_rest
from bench.q7g_replay_hunt import ACC, T_OUT, path
from bench.session import bench_session
from mks_driver import motor as mks


def main() -> int:
    arg = sys.argv[1:] + [None] * 7
    t0, t1 = float(arg[0] or 1.2), float(arg[1] or 2.0)
    repeats = int(arg[2] or 6)
    hz = int(arg[3] or 500)
    offset = int(arg[4] or -3)
    scale = float(arg[5] or 1.5)
    thin = int(arg[6] or 1)
    wrong = 0
    record = []
    with bench_session("q7l_window") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        print(f"window {t0}..{t1} s of the path, {hz} Hz, speed offset {offset:+d}, scale {scale}, thin {thin}")
        for case in range(repeats):
            go_from_rest(s, s.start)
            sent = []
            begin = time.monotonic()
            n = 0
            while True:
                t = t0 + n / hz
                if t > t1:
                    break
                delay = begin + n / hz - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                n += 1
                if t > T_OUT and thin > 1 and (n % thin):
                    continue
                position, rpm = path(t, scale)
                speed = max(3, round(rpm) + offset)
                target = round(position)
                tx = time.monotonic()
                s.move_abs(speed, ACC, s.start + target, replace=True)
                sent.append(dict(t=t, tx=tx, ack_ms=(time.monotonic() - tx) * 1e3, speed=speed, target=target))
            last = sent[-1]
            trail = []
            while time.monotonic() < last["tx"] + 2.0:
                trail.append(m.read_encoder() - s.start)
                time.sleep(0.02)
            s.wait_still(timeout_s=15.0)
            m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)
            end = m.read_encoder() - s.start
            ok = abs(end - last["target"]) < 30
            wrong += not ok
            note = ""
            if not ok:
                after = [k for k in sent if k["t"] > T_OUT] or sent
                rep = min(after, key=lambda k: abs(k["target"] - end))
                note = (f"  REPEATED the command of path time {rep['t']:.3f} s "
                        f"(speed {rep['speed']}, target {rep['target']:+d})")
            print(f"case {case + 1}: {len(sent)} commands, highest position {max(trail):+6d}, "
                  f"last target {last['target']:+6d}, ends {end:+6d}  {'ok' if ok else 'WRONG'}{note}", flush=True)
            record.append(dict(case=case + 1, end=end, sent=sent))
        go_from_rest(s, s.start)
        with open(f"{s.stem}.ticks.json", "x") as out:
            json.dump(dict(t0=t0, t1=t1, hz=hz, offset=offset, scale=scale, thin=thin, cases=record), out)
    print(f"{wrong} of {repeats} wrong")
    return 0


if __name__ == "__main__":
    sys.exit(main())
