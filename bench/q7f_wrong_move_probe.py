"""Follow-up to question 7: what does the motor believe during a wrong-place move?

Reproduces the case that went wrong most often (a 500 Hz stream, then one move
back to the start 0.2 s later), and this time polls the motor's own view every
20 ms from the end of the stream until it is at rest again:

    0x31  real position
    0x39  angle error = commanded angle minus real angle
    0xF1  motion state

Real position plus angle error is where the motor's controller is trying to be
at that moment. If that sum runs away from the target, the fault is in how the
motor plans the move, not in how it follows the plan.

The stream itself is not polled, so it is the same on the bus as in q7c.

With a third and fourth argument the stream is scaled (0.5 = half a revolution
out and back, so half the speeds too) and the follow-up move gets another
speed. If the wrong move is an old stream command run again, its speed and end
point follow the scaled stream, whatever the follow-up move says.

    python -m bench.q7f_wrong_move_probe [Hz] [cases] [scale] [follow-up speed]
"""

import sys
import time

from bench.q7_command_rate import ACC, path
from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session
from mks_driver import motor as mks
from mks_driver.units import COUNTS_PER_REV as REV


def main() -> int:
    hz = int(sys.argv[1]) if len(sys.argv) > 1 else 500
    cases = int(sys.argv[2]) if len(sys.argv) > 2 else 5
    scale = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    follow_speed = int(sys.argv[4]) if len(sys.argv) > 4 else 30

    def stream(s) -> None:
        """q7's stream with replies awaited, scaled in distance and speed."""
        begin = time.monotonic()
        for tick in range(int(4.0 * hz) + 1):
            delay = begin + tick / hz - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            position, rpm = path(tick / hz)
            speed = max(3, round(abs(rpm) * scale) + 2)
            s.move_abs(speed, ACC, s.start + round(position * scale), replace=True)

    with bench_session("q7f_wrong_move_probe") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)

        def probe(t0: float, label: str, rows: list) -> None:
            position = m.read_encoder() - s.start
            # Angle error in encoder counts, so the two can be added.
            error = m.read_angle_error() * REV / mks.ANGLE_ERROR_PER_REV
            rows.append((time.monotonic() - t0, label, position, error, m.query_status()))

        for case in range(cases):
            go_from_rest(s, s.start)
            stream(s)
            t0 = time.monotonic() + 0.2  # the moment the follow-up move is sent
            rows = []
            while time.monotonic() < t0 - 0.03:
                probe(t0, "after stream", rows)
                time.sleep(0.02)
            time.sleep(max(0.0, t0 - time.monotonic()))
            unread = [f.payload[0] for f in m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)]
            s.move_abs(follow_speed, 100, s.start)
            end = time.monotonic() + 12.0
            while not m.bus.pending(m.can_id, mks.MOVE_ABS_AXIS) and time.monotonic() < end:
                probe(t0, "moving", rows)
                time.sleep(0.02)
            done = m.wait_done(mks.MOVE_ABS_AXIS, 1.0)
            done_at = time.monotonic() - t0
            for _ in range(5):
                probe(t0, "after status 2", rows)
                time.sleep(0.1)
            final = rows[-1][2]
            verdict = "ok" if abs(final) <= 50 else "WRONG PLACE"
            moving = [r for r in rows if r[1] == "moving"]
            top = max(
                (abs(b[2] - a[2]) / REV / ((b[0] - a[0]) / 60) for a, b in zip(moving, moving[4:])),
                default=0.0,
            )
            print(f"\ncase {case + 1}: {hz} Hz, scale {scale}, follow-up speed {follow_speed}, "
                  f"top speed seen {top:.1f} RPM, unread before the move {unread[-3:]}, "
                  f"status {done} after {done_at:.2f} s, ends {final:+d} from target  {verdict}")
            print("     t (s)  phase            position   angle error   position+error  state")
            step = max(1, len(rows) // 30)
            for i, (t, label, position, error, state) in enumerate(rows):
                if abs(final) > 50 and (i % step == 0 or label != "moving"):
                    print(f"  {t:8.3f}  {label:15s} {position:+9d} {error:+12.0f} {position + error:+15.0f}  {state}")
        go_from_rest(s, s.start)
    return 0


if __name__ == "__main__":
    sys.exit(main())
