"""Bench check: emergency stop (0xF7) from speed mode.

Sequence: enable, run with dir_bit 0 at speed 60, send 0xF7 after 0.8 s, look at
the state the motor is left in, then return to the start.

PASS needs: 0xF7 acknowledged, the shaft at rest within 10 degrees of where it
was when the stop was sent, and status 1 (stopped).

    python -m bench.check_estop
"""

import sys
import time

from bench.encoder_reader import COUNTS_PER_REV as EXT_COUNTS_PER_REV
from bench.session import bench_session
from mks_driver import motor as mks

READ_EN = 0x3A


def main() -> int:
    with bench_session("check_estop") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        samples, _ = s.run_speed_timed(0, 60, 10, 0.8, stop_acc=None)  # raises if not acknowledged
        s.wait_still()
        coast_deg = (s.encoder.latest().count - samples[-1][1]) * 360 / EXT_COUNTS_PER_REV
        status = s.motor.query_status()
        print(f"moved {coast_deg:+.2f} degrees after the last sample before the stop")
        print(f"status {status}   En={s.motor.send_raw(READ_EN).payload.hex()}")
        print(f"0xF6 replies after the stop: {s.late_replies(mks.SPEED_MODE, 1.0)}")
        ok = status == 1 and abs(coast_deg) <= 10
        # If the stop left the motor disabled or locked, this raises, which is
        # worth knowing.
        s.return_to_start()
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
