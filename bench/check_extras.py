"""Bench check: read speed (0x32), angle error (0x39), stall protection (0x3E, 0x3D).

Runs in speed mode at 30 for 2.9 s in each direction, inside the standard bench
limits, and reads the motor's own speed and angle error while it turns.

PASS needs: speed reads 0 at rest and within 2 of +/-30 at the end of the run,
with the sign of the encoder's direction; protection reads False.

It also sends "release protection" once with nothing tripped, to record what
the motor answers in that case. That answer is printed, not judged.

    python -m bench.check_extras
"""

import sys
import time

from bench.session import bench_session
from mks_driver import motor as mks

SPEED, ACC, RUN_S = 30, 10, 2.9  # 1.5 turns: inside the window


def main() -> int:
    with bench_session("check_extras") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        rest_speed, rest_error = m.read_speed(), m.read_angle_error()
        protected = m.read_protection()
        print(f"at rest: speed {rest_speed}  angle error {rest_error}  protected {protected}")
        release = m.send_raw(mks.RELEASE_PROTECTION)
        print(f"release with nothing tripped: reply payload {release.payload.hex(' ')}")

        ok = rest_speed == 0 and protected is False
        for dir_bit, sign in ((1, +1), (0, -1)):
            before = m.read_encoder()
            started = time.monotonic()
            speeds, errors = [], []

            def read() -> None:
                errors.append(m.read_angle_error())
                # 0x32 is a one-second average that updates once per second
                # (q14_speed_reading), so only late readings show the full speed.
                if time.monotonic() - started > RUN_S - 0.3:
                    speeds.append(m.read_speed())

            s.run_speed_timed(dir_bit, SPEED, ACC, RUN_S, stop_acc=ACC, on_poll=read)
            s.wait_still()
            moved = m.read_encoder() - before
            print(
                f"dir_bit {dir_bit}: encoder moved {moved:+d}  speed read {min(speeds)}..{max(speeds)}  "
                f"angle error {min(errors)}..{max(errors)} (of {mks.ANGLE_ERROR_PER_REV}/rev)"
            )
            ok = ok and all(abs(v - sign * SPEED) <= 2 for v in speeds) and moved * sign > 0
        time.sleep(2.5)  # the speed reading needs up to 2 s to fall back to 0
        print(f"at rest again: speed {m.read_speed()}  angle error {m.read_angle_error()}")
        s.return_to_start()
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
