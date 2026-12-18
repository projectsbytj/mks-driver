"""Bench check: absolute move by axis (0xF5).

Sequence: enable, move to start + DELTA, come to rest, move back to the start.

PASS needs, for both moves: immediate status 1, completion status 2, the motor's
encoder within 0.5 degree of the target, and the external encoder showing the
same distance within 1 degree.

    python -m bench.check_move_abs [--delta COUNTS] [--speed N] [--acc N]
"""

import argparse
import sys
import time

from bench.session import bench_session, ext_to_motor_counts
from mks_driver import motor as mks
from mks_driver.units import counts_to_degrees

MOTOR_TOLERANCE_DEG = 0.5
EXTERNAL_TOLERANCE_DEG = 1.0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--delta", type=int, default=4096, help="counts; 4096 = 90 degrees")
    parser.add_argument("--speed", type=int, default=60)
    parser.add_argument("--acc", type=int, default=10)
    args = parser.parse_args()

    ok = True
    with bench_session("check_move_abs") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        for target in (s.start + args.delta, s.start):
            motor0, ext0 = s.positions()
            sent = time.monotonic()
            first = s.move_abs(args.speed, args.acc, target)
            done = s.motor.wait_done(mks.MOVE_ABS_AXIS, timeout_s=15.0)
            took = time.monotonic() - sent
            s.wait_still()
            motor1, ext1 = s.positions()

            motor_moved = motor1 - motor0
            ext_moved = ext_to_motor_counts(ext1 - ext0)
            target_error = counts_to_degrees(motor1 - target)
            # Compare sizes only: which way each encoder counts is bench question 1.
            mismatch = counts_to_degrees(abs(ext_moved) - abs(motor_moved))
            print(
                f"move to {target}: status {first} then {done} after {took:.2f} s\n"
                f"  motor encoder  {motor_moved:+d} counts (ends {target_error:+.2f} deg from target)\n"
                f"  external       {ext_moved:+.0f} counts in motor units "
                f"(size differs by {mismatch:+.2f} deg)"
            )
            ok = ok and (
                first == mks.STATUS_STARTING
                and done == mks.STATUS_COMPLETE
                and abs(target_error) <= MOTOR_TOLERANCE_DEG
                and abs(mismatch) <= EXTERNAL_TOLERANCE_DEG
            )
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
