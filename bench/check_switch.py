"""Bench check: watch the limit switch on IN_1. Sends no motion command.

Polls IN_1 and the motor encoder for a while and prints every change, so the
level that means "pressed" is recorded before any homing setting is written.

    python -m bench.check_switch [seconds]
"""

import sys
import time

from bench.session import bench_session


def main(seconds: float = 20.0) -> int:
    with bench_session("check_switch") as s:
        level = s.motor.read_io() & 1
        print(f"IN_1 = {level} at the start. Press and release the switch by hand now.")
        changes = 0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = s.motor.read_io() & 1
            if now != level:
                changes += 1
                level = now
                print(f"  IN_1 -> {level}   motor encoder {s.motor.read_encoder()}")
            time.sleep(0.02)
        print(f"{changes} change(s); IN_1 = {level} at the end")
    return 0


if __name__ == "__main__":
    sys.exit(main(*(float(a) for a in sys.argv[1:2])))
