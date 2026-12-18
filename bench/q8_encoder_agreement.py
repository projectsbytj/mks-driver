"""Bench question 8: does the motor's encoder agree with the external one?

Makes 40 moves from rest to random targets within 1.5 revolutions of the start
(fixed random seed, speed 60, acc 50). At rest after each, compares the motor's
encoder (0x31) with the external encoder, converted to motor counts. The
external encoder counts the other way, so its sign is flipped.

The external encoder resolves 0.15 degrees (6.8 motor counts).

    python -m bench.q8_encoder_agreement
"""

import math
import random
import sys
import time

from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session, ext_to_motor_counts
from mks_driver.units import COUNTS_PER_REV as REV
from mks_driver.units import counts_to_degrees

MOVES = 40


def main() -> int:
    rng = random.Random(42)
    differences, target_errors = [], []
    with bench_session("q8_encoder_agreement") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        motor0, ext0 = s.positions()
        for number in range(MOVES):
            # The last move returns to the start, to show any drift directly.
            target = s.start if number == MOVES - 1 else s.start + rng.randint(-3 * REV // 2, 3 * REV // 2)
            s.wait_still()
            s.move_abs(60, 50, target, replace=True)
            s.motor.wait_done(0xF5, 20.0)
            s.wait_still()
            time.sleep(0.2)
            motor, ext = s.positions()
            difference = (motor - motor0) + ext_to_motor_counts(ext - ext0)
            differences.append(counts_to_degrees(difference))
            target_errors.append(motor - target)
            print(f"{number + 1:2d}: target {target - s.start:+7d}  motor error {motor - target:+3d} counts  "
                  f"encoders differ by {differences[-1]:+.2f} deg")
        go_from_rest(s, s.start)
    mean = sum(differences) / len(differences)
    spread = math.sqrt(sum((d - mean) ** 2 for d in differences) / len(differences))
    print(f"\nmotor encoder vs target: max {max(abs(e) for e in target_errors)} counts")
    print(f"motor vs external encoder: mean {mean:+.2f} deg, std {spread:.2f}, "
          f"min {min(differences):+.2f}, max {max(differences):+.2f}, back at the start {differences[-1]:+.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
