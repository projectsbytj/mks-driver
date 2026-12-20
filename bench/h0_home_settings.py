"""Homing step 0: read, and optionally write, the motor's homing settings.

    python -m bench.h0_home_settings                 read only
    python -m bench.h0_home_settings write TRIG DIR SPEED ENDLIMIT [protect]

    TRIG      1 = IN_1 high means pressed, 0 = low
    DIR       the manual's homeDir bit: 0 = "CW", 1 = "CCW"
    SPEED     homing speed, at most safety.MAX_HOME_SPEED
    ENDLIMIT  1 = the switch also acts as an end limit
    protect   also turn stall protection on (0x88)

WRITES TO THE MOTOR'S FLASH. Sends no motion command.
"""

import sys

from bench import safety
from bench.session import bench_session
from mks_driver import motor as mks

CODES = {"home params (0x90)": mks.SET_HOME_PARAMS, "protection (0x88)": mks.SET_PROTECTION}


def _show(s) -> None:
    for name, code in CODES.items():
        print(f"  {name}: {s.motor.read_setting(code).hex(' ')}")


def main(args: list[str]) -> int:
    with bench_session("h0_home_settings") as s:
        print("before:")
        _show(s)
        if args[:1] == ["write"]:
            trig, direction, speed, end_limit = (int(a) for a in args[1:5])
            if not 0 < speed <= safety.MAX_HOME_SPEED:
                raise safety.LimitError(f"home speed {speed} is outside 1..{safety.MAX_HOME_SPEED}")
            s.motor.set_home_params(bool(trig), bool(direction), speed, bool(end_limit))
            if args[5:6] == ["protect"]:
                s.motor.set_protection(True)
            print("after:")
            _show(s)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
