"""Homing question 11: how repeatable is homing? Many runs, checked externally.

Each run moves the shaft away from the switch, homes (0x91) under the
watchdog, and records where the EXTERNAL encoder ends up. The external encoder
is never zeroed, so the spread of its readings is the repeatability of the
home position. The motor must already be homed and resting on the switch.

    python -m bench.h3_repeat [runs]      default 20

The last two runs start ON the switch instead, to record the back-off.
The rig allows 270 degrees from home; the largest move here is 90.
"""

import json
import statistics
import sys

from bench import safety
from bench.h2_home import home_watched
from bench.session import bench_session, ext_to_motor_counts
from mks_driver import motor as mks

HOMING_DIRECTION = -1  # measured: negative counts turn towards the switch
AWAY = (1024, 2048, 4096, 683)  # start offsets in counts: 22.5, 45, 90, 15 degrees
LIMITS = safety.Limits(max_speed=60, lowest=-100, highest=4200, window_counts=4300)  # for the moves; homing has its own watchdog


def main(runs: int = 20) -> int:
    with bench_session("h3_repeat", LIMITS) as s:
        if abs(s.start) > 100:
            raise safety.LimitError(f"not at home: encoder reads {s.start}")
        results = []
        for run in range(runs):
            on_switch = run >= runs - 2
            if not on_switch:
                s.move_abs(speed=60, acc=10, target=AWAY[run % len(AWAY)])
                s.motor.wait_done(mks.MOVE_ABS_AXIS, timeout_s=10.0)
                s.wait_still()
            result = home_watched(s, HOMING_DIRECTION, allow_pressed=on_switch)
            results.append(result)
            print(f"run {run + 1:2d}: from {result['start']:5d}  replies {result['replies']}  "
                  f"external {result['ext_end']:4d}  motor {result['motor_end']:3d}  "
                  f"{result['seconds']} s  IN_1 {result['in1_end']}")
        missing = sum(r["replies"][1] is None for r in results)
        print(f"{missing} of {len(results)} runs ended without a done reply")
        ext = [r["ext_end"] for r in results]
        spread = ext_to_motor_counts(max(ext) - min(ext))
        print(f"external home position: min {min(ext)} max {max(ext)} "
              f"stdev {statistics.pstdev(ext):.2f} external counts; "
              f"spread {spread:.0f} motor counts = {spread * 360 / 16384:.2f} degrees")
        with open(f"{s.stem}.json", "x") as out:
            json.dump(results, out)
    return 0


if __name__ == "__main__":
    sys.exit(main(*(int(a) for a in sys.argv[1:2])))
