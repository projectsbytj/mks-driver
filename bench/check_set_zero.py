"""Bench check: set the current position as zero (0x92).

1. Move +4096 counts (90 degrees) from the start.
2. Set zero there. The motor must not move, and its position must read 0.
3. Move to -4096 in the new coordinates, which is the original start. The
   external encoder must be back where it began.
4. Set zero again, so the motor's zero ends where it was before the check.

PASS needs all of that, with the external encoder as the witness that the
shaft did not move during either "set zero".

    python -m bench.check_set_zero
"""

import sys
import time

from bench.session import bench_session, ext_to_motor_counts
from mks_driver import motor as mks

STEP = 4096


def main() -> int:
    with bench_session("check_set_zero") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        _, ext_start = s.positions()
        ok = True

        def set_zero_here(expected_before: int) -> None:
            nonlocal ok
            before, ext_before = s.positions()
            m.set_zero()
            time.sleep(0.3)
            after, ext_after = s.positions()
            # The session's window is measured from s.start, in the motor's
            # coordinates, so it has to move with the zero.
            s.start -= before
            print(f"set zero: position {before:+d} -> {after:+d}, "
                  f"external encoder moved {ext_after - ext_before:+d} counts")
            ok = ok and abs(before - expected_before) <= 20 and abs(after) <= 8
            ok = ok and abs(ext_after - ext_before) <= 2

        s.move_abs(60, 10, s.start + STEP)
        m.wait_done(mks.MOVE_ABS_AXIS, 10.0)
        s.wait_still()
        set_zero_here(s.start + STEP)

        s.move_abs(60, 10, -STEP)
        m.wait_done(mks.MOVE_ABS_AXIS, 10.0)
        s.wait_still()
        position, ext = s.positions()
        back = ext_to_motor_counts(ext - ext_start)
        print(f"moved to {position:+d} in the new coordinates; external encoder is "
              f"{back:+.0f} motor counts from where it began")
        ok = ok and abs(position + STEP) <= 20 and abs(back) <= 40
        set_zero_here(-STEP)
        print(f"status {m.query_status()}  position {m.read_encoder():+d}")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
