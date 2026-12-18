"""Bench check: speed mode (0xF6) and its stop.

Sequence: enable; run with dir_bit 0 for 1.5 s and stop with a ramp; the same
with dir_bit 1; return to the start. At speed 60 a run covers at most 1.5
revolutions, inside the +/-2 revolution window.

PASS needs: the two dir_bit values turn opposite ways, the steady speed is
within 5% of the commanded value, and the motor ends stopped (status 1).

    python -m bench.check_speed [--speed N] [--acc N]
"""

import argparse
import sys
import time

from bench.encoder_reader import COUNTS_PER_REV as EXT_COUNTS_PER_REV
from bench.session import bench_session

RUN_S = 1.5


def steady_rpm(samples: list[tuple[int, int]]) -> float:
    """Speed over the last 0.4 s of the run, from the external encoder."""
    t1, c1 = samples[-1]
    t0, c0 = next(s for s in samples if s[0] >= t1 - 400_000)
    return (c1 - c0) / EXT_COUNTS_PER_REV / ((t1 - t0) / 60e6)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--speed", type=int, default=60)
    parser.add_argument("--acc", type=int, default=10)
    args = parser.parse_args()

    rpm = {}
    with bench_session("check_speed") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        for dir_bit in (0, 1):
            motor0, _ = s.positions()
            samples, stops = s.run_speed_timed(dir_bit, args.speed, args.acc, RUN_S, stop_acc=args.acc)
            s.wait_still()
            motor1, _ = s.positions()
            rpm[dir_bit] = steady_rpm(samples)
            print(
                f"dir_bit {dir_bit}: external encoder {rpm[dir_bit]:+.2f} RPM steady, "
                f"motor encoder moved {motor1 - motor0:+d} counts, stop replies {stops}"
            )
        status = s.motor.query_status()
        s.return_to_start()
    opposite = rpm[0] * rpm[1] < 0
    accurate = all(abs(abs(v) - args.speed) <= 0.05 * args.speed for v in rpm.values())
    ok = opposite and accurate and status == 1
    print("PASS" if ok else f"FAIL (opposite={opposite} accurate={accurate} status={status})")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
