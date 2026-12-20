"""Homing question 12: what does EndLimit = 1 change?

Stores EndLimit = 1, homes (the manual requires one go-home after the change),
then tries moves away from, towards and into the switch, and records every
reply. Afterwards EndLimit = 0 is stored again and the motor is homed once more.

    python -m bench.h4_end_limit

WRITES TO THE MOTOR'S FLASH (0x90, twice). The motor must be homed and resting
on the switch. The deepest target is PAST counts beyond home, which the switch
lever tolerates; if EndLimit works the motor never gets there.
"""

import json
import sys

from bench import safety
from bench.h2_home import home_watched
from bench.session import bench_session
from mks_driver import motor as mks
from mks_driver.bus import ReplyTimeout

HOMING_DIRECTION = -1
HOME_SPEED = 10
PAST = -40  # target beyond the home position: 0.9 degrees into the switch
LIMITS = safety.Limits(max_speed=30, lowest=PAST, highest=2100, window_counts=2200)
READ_ENABLE = 0x3A  # reads whether the shaft is energised


def _try_move(s, label: str, speed: int, target: int) -> dict:
    """Send one checked move and record whatever comes back, errors included."""
    s.motor.bus.drain(s.motor.can_id, mks.MOVE_ABS_AXIS)
    record = {"label": label, "target": target, "from": s.motor.read_encoder()}
    try:
        record["ack"] = s.move_abs(speed, 10, target)
        if record["ack"] == mks.STATUS_STARTING:
            record["end"] = s.motor.wait_done(mks.MOVE_ABS_AXIS, timeout_s=8.0)
    except (mks.MotorError, ReplyTimeout) as error:
        record["error"] = repr(error)  # part of the measurement, so recorded, not hidden
    s.wait_still()
    record.update(at=s.motor.read_encoder(), in1=s.motor.read_io() & 1,
                  enabled=s.motor.send_raw(READ_ENABLE).payload.hex(),
                  status=s.motor.query_status())
    print(record)
    return record


def _home(s, end_limit: bool) -> dict:
    s.motor.set_home_params(trig_high=True, dir_ccw=True, speed=HOME_SPEED, end_limit=end_limit)
    result = home_watched(s, HOMING_DIRECTION, allow_pressed=True)
    result.pop("samples")
    result["enabled_after"] = s.motor.send_raw(READ_ENABLE).payload.hex()
    result["params_after"] = s.motor.read_setting(mks.SET_HOME_PARAMS).hex()
    print(result)
    return result


def main() -> int:
    with bench_session("h4_end_limit", LIMITS) as s:
        if abs(s.start) > 100:
            raise safety.LimitError(f"not at home: encoder reads {s.start}")
        log = {"home_with_limit": _home(s, end_limit=True), "moves": []}
        try:
            for label, speed, target in (
                ("into the pressed switch", 10, PAST),
                ("away from the switch", 30, 1000),
                ("back, to a target past the switch", 10, PAST),
                ("into the switch again", 10, PAST),
                ("away again", 30, 500),
            ):
                log["moves"].append(_try_move(s, label, speed, target))
        finally:
            log["home_without_limit"] = _home(s, end_limit=False)
            with open(f"{s.stem}.json", "x") as out:
                json.dump(log, out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
