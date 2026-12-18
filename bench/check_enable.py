"""Bench check: enable / disable (0xF3).

Sequence: disable, wait 1 s, enable, wait 1 s. No move command is sent, but the
shaft is released and re-energised, so it may twitch.

PASS needs: both commands acknowledged (status 1) and the shaft within 2 degrees
of where it started. The En reading (0x3A) is printed for information.

    python -m bench.check_enable
"""

import sys
import time

from bench.session import bench_session, ext_to_motor_counts
from mks_driver.units import counts_to_degrees

READ_EN = 0x3A


def main() -> int:
    with bench_session("check_enable") as s:
        motor0, ext0 = s.positions()
        print(f"before:   En={s.motor.send_raw(READ_EN).payload.hex()}")
        for on in (False, True):
            s.motor.enable(on)  # raises if the motor reports failure
            time.sleep(1.0)
            motor, ext = s.positions()
            print(
                f"enable({on}): En={s.motor.send_raw(READ_EN).payload.hex()}  "
                f"motor moved {motor - motor0:+d} counts, "
                f"external {ext_to_motor_counts(ext - ext0):+.0f} (in motor counts)"
            )
        moved_deg = counts_to_degrees(ext_to_motor_counts(ext - ext0))
        ok = abs(moved_deg) <= 2.0
    print("PASS" if ok else f"FAIL: shaft ended {moved_deg:+.2f} degrees from the start")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
