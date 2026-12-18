"""Bench check: the three read commands. Sends no motion command.

PASS needs: status 1 (stopped) and both encoders steady over 2 s.

    python -m bench.check_reads
"""

import sys
import time

from bench.session import bench_session


def main() -> int:
    with bench_session("check_reads") as s:
        status = s.motor.query_status()
        io = s.motor.read_io()
        first = s.positions()
        time.sleep(2.0)
        last = s.positions()
        print(f"status={status}  io={io:#04x} (IN_1={io & 1})")
        print(f"motor encoder {first[0]} -> {last[0]}   external {first[1]} -> {last[1]}")
        samples, missed = s.encoder.stats()
        print(f"external encoder: {samples} samples, {missed} missed")
        # A held shaft dithers by a few counts; more means it is really moving.
        ok = status == 1 and abs(last[0] - first[0]) <= 8 and abs(last[1] - first[1]) <= 2 and missed == 0
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
