"""Bench check: the stop form of the absolute move (0xF5 with speed 0).

Sequence: enable, start a one-revolution move, send the stop form 0.4 s later,
watch for further replies, then return to the start.

PASS needs: the shaft at rest well short of the target, and motor status 1
(stopped). The reply statuses are printed; their order is what we want to learn.

    python -m bench.check_stop_move [--stop-acc N]      (0 = immediate stop)
"""

import argparse
import sys
import time

from bench.session import bench_session
from mks_driver import motor as mks
from mks_driver.units import COUNTS_PER_REV


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--stop-acc", type=int, default=10)
    args = parser.parse_args()

    with bench_session("check_stop_move") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        target = s.start + COUNTS_PER_REV
        print(f"move to {target}: status {s.move_abs(60, 10, target)}")
        time.sleep(0.4)
        # No completion reply can be waiting yet, so the driver accepts the stop.
        print(f"stop (acc {args.stop_acc}): status {s.stop_move_abs(args.stop_acc)}")
        s.wait_still()
        print(f"further 0xF5 replies within 1 s: {s.late_replies(mks.MOVE_ABS_AXIS, 1.0)}")
        position, _ = s.positions()
        status = s.motor.query_status()
        travelled = (position - s.start) / COUNTS_PER_REV
        print(f"at rest after {travelled:.3f} of 1 revolution; status {status}")
        ok = status == 1 and 0.02 < travelled < 0.9
        s.return_to_start()
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
