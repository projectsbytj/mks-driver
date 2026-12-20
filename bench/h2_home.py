"""Homing step 2: one go-home (0x91) under a watchdog.

Homing is the one move with no target: only the switch ends it. So the host
watches the encoder the whole time and sends emergency stop if the shaft

* turns the wrong way by more than WRONG_WAY counts,
* travels further than MAX_TRAVEL counts (more than the rig's whole range), or
* has not finished after the timeout.

Homing counts as finished when the "done" reply (status 2) arrives, or when
the motor's status (0xF1) has been back from "homing" for 0.5 s.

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

STATUS_HOMING = 5  # value of query_status() (0xF1) while homing runs
WRONG_WAY = COUNTS_PER_REV * 5 // 360  # 5 degrees
MAX_TRAVEL = COUNTS_PER_REV * 285 // 360  # the rig allows 270 degrees


BACK_OFF = COUNTS_PER_REV * 200 // 360  # allowed wrong-way travel when starting on the switch


def home_watched(s, direction: int, timeout_s: float = 12.0, allow_pressed: bool = False) -> dict:
    """Run one go-home under the watchdog described above and return what happened.

    Args:
        s: the bench session.
        direction: -1 or +1, the sign of the encoder change expected.
        allow_pressed: start even if the switch already reads pressed. The
            motor then backs off first, so up to BACK_OFF counts of wrong-way
            travel are accepted instead of WRONG_WAY.
    """
    if direction not in (-1, 1):
        raise ValueError("direction must be -1 or +1")
    params = s.motor.read_setting(mks.SET_HOME_PARAMS)
    trig, speed = params[0], int.from_bytes(params[2:4], "big")
    if not 0 < speed <= safety.MAX_HOME_SPEED:
        raise safety.LimitError(f"stored home speed {speed} is outside 1..{safety.MAX_HOME_SPEED}")
    pressed = (s.motor.read_io() & 1) == trig
    if pressed and not allow_pressed:
        raise safety.LimitError("the switch already reads pressed")
    wrong_way = BACK_OFF if pressed else WRONG_WAY
    start, ext_start = s.positions()

    samples = []  # (host ns, motor counts, IN_1, motor status 0xF1)
    first = s.motor.go_home()
    began = time.monotonic()
    idle_since = None  # when the status last left "homing" (5)
    while not s.motor.bus.pending(s.motor.can_id, mks.GO_HOME):
        position, level = s.motor.read_encoder(), s.motor.read_io() & 1
        status = s.motor.query_status()
        samples.append((time.monotonic_ns(), position, level, status))
        # Measured: homing can end (status back to 1, encoder zeroed) without
        # ever sending the "done" reply. So the status ends the wait as well.
        if status == STATUS_HOMING:
            idle_since = None
        elif idle_since is None:
            idle_since = time.monotonic()
        elif time.monotonic() - idle_since > 0.5:
            break
        travelled = (position - start) * direction
        if status == STATUS_HOMING and (travelled < -wrong_way or travelled > MAX_TRAVEL):
            # Homing zeroes the encoder when it ends, which looks like a
            # jump. Give the "done" reply a moment before calling it a fault.
            time.sleep(0.005)
            if s.motor.bus.pending(s.motor.can_id, mks.GO_HOME):
                break
            raise safety.LimitError(f"homing went to {position} from {start}")
        if time.monotonic() - began > timeout_s:
            raise TimeoutError(f"homing not finished after {timeout_s} s")
    replies = s.motor.bus.drain(s.motor.can_id, mks.GO_HOME)
    done = replies[0].payload[0] if replies else None  # None: no "done" reply came
    took = time.monotonic() - began
    s.wait_still()
    late = s.late_replies(mks.GO_HOME, 0.5)
    motor_end, ext_end = s.positions()
    # The last sample that still counts from the old zero: where homing stopped.
    old_zero = [p for _, p, _, _ in samples if abs(p - samples[-1][1]) > 50 or len(samples) < 2]
    return {
        "direction": direction, "params": params.hex(), "started_pressed": pressed,
        "replies": [first, done] + late, "seconds": round(took, 3), "start": start,
        "stopped_at_old_zero": old_zero[-1] if old_zero else None,
        "motor_end": motor_end, "ext_travel": ext_end - ext_start, "ext_end": ext_end,
        "in1_end": s.motor.read_io() & 1, "status_end": s.motor.query_status(),
        "samples": samples,
    }


def main(direction: int, timeout_s: float = 12.0) -> int:
    with bench_session("h2_home") as s:
        result = home_watched(s, direction, timeout_s)
        with open(f"{s.stem}.json", "x") as out:
            json.dump(result, out)
        print({k: v for k, v in result.items() if k != "samples"})
    return 0


if __name__ == "__main__":
    sys.exit(main(int(sys.argv[1]), *(float(a) for a in sys.argv[2:3])))
