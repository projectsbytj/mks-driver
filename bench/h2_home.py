"""Homing step 2: one go-home (0x91) under a watchdog.

Homing is the one move with no target: only the switch ends it. So the host
watches the encoder the whole time and sends emergency stop if the shaft

* turns the wrong way by more than WRONG_WAY counts,
* travels further than MAX_TRAVEL counts (more than the rig's whole range), or
* has not finished after the timeout.

    python -m bench.h2_home DIRECTION [timeout_s]

    DIRECTION  -1 or +1: the sign of the encoder change expected while homing

The homing settings must already be stored (bench.h0_home_settings). Refuses
to start if the switch already reads "pressed", so the first runs test one
behaviour at a time.
"""

import json
import sys
import time

from bench import safety
from bench.session import bench_session
from mks_driver import motor as mks
from mks_driver.units import COUNTS_PER_REV

WRONG_WAY = COUNTS_PER_REV * 5 // 360  # 5 degrees
MAX_TRAVEL = COUNTS_PER_REV * 285 // 360  # the rig allows 270 degrees


def main(direction: int, timeout_s: float = 8.0) -> int:
    if direction not in (-1, 1):
        raise ValueError("DIRECTION must be -1 or +1")
    with bench_session("h2_home") as s:
        params = s.motor.read_setting(mks.SET_HOME_PARAMS)
        trig, speed = params[0], int.from_bytes(params[2:4], "big")
        if not 0 < speed <= safety.MAX_HOME_SPEED:
            raise safety.LimitError(f"stored home speed {speed} is outside 1..{safety.MAX_HOME_SPEED}")
        if (s.motor.read_io() & 1) == trig:
            raise safety.LimitError("the switch already reads pressed")
        ext_start = s.encoder.latest().count
        print(f"home params {params.hex(' ')}; homing at speed {speed}")

        samples = []  # (host ns, motor counts, IN_1)
        first = s.motor.go_home()
        began = time.monotonic()
        while not s.motor.bus.pending(s.motor.can_id, mks.GO_HOME):
            position, level = s.motor.read_encoder(), s.motor.read_io() & 1
            samples.append((time.monotonic_ns(), position, level))
            travelled = (position - s.start) * direction
            if travelled < -WRONG_WAY or travelled > MAX_TRAVEL:
                # Homing zeroes the encoder when it ends, which looks like a
                # jump. Give the "done" reply a moment before calling it a fault.
                time.sleep(0.005)
                if s.motor.bus.pending(s.motor.can_id, mks.GO_HOME):
                    break
                raise safety.LimitError(f"homing went to {position} from {s.start}")
            if time.monotonic() - began > timeout_s:
                raise TimeoutError(f"homing not finished after {timeout_s} s")
        done = s.motor.wait_done(mks.GO_HOME, timeout_s=1.0)
        took = time.monotonic() - began
        s.wait_still()
        late = s.late_replies(mks.GO_HOME, 0.5)
        motor_end, ext_end = s.positions()
        result = {
            "direction": direction, "params": params.hex(), "replies": [first, done] + late,
            "seconds": round(took, 3), "start": s.start, "last_before_done": samples[-1][1] if samples else None,
            "motor_end": motor_end, "ext_travel": ext_end - ext_start, "ext_end": ext_end,
            "in1_end": s.motor.read_io() & 1, "status_end": s.motor.query_status(),
            "samples": samples,
        }
        with open(f"{s.stem}.json", "x") as out:
            json.dump(result, out)
        print({k: v for k, v in result.items() if k != "samples"})
    return 0


if __name__ == "__main__":
    sys.exit(main(int(sys.argv[1]), *(float(a) for a in sys.argv[2:3])))
