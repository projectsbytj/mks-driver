"""Read the motor's stored settings and bring them to the standard configuration.

    python -m bench.configure_motor              compare, and offer each change
    python -m bench.configure_motor --read-only  compare only, never write

The standard configuration is what this driver was measured with:

    work mode         5 (SR_vFOC)   motion commands over CAN need an SR_ mode,
                                    and vFOC is the closed-loop one
    working current   2000 mA       the value used for every bench result
    respond / active  1 / 1         status 1 at the start of a move and status 2
                                    at the end; the driver relies on both

Everything else is shown but left alone. In particular this script never
changes the CAN ID or bitrate (the motor would stop answering), and never
calibrates or restores defaults.

Each of the three settings is written to the motor's flash, so the script asks
before every single write and reads the setting back afterwards. It sends no
motion command. The frame log goes to traces/configure_motor_NN.can.csv.
"""

from __future__ import annotations

import argparse
import sys

from bench.session import CAN_ID, _free_stem, refuse_if_other_controller_runs
from mks_driver import motor as mks
from mks_driver.bus import Bus

# Shown in this order. Codes are the commands that set each value.
SETTINGS = {
    0x82: "work mode",
    0x83: "working current (mA)",
    0x84: "subdivision",
    0x85: "En pin active level",
    0x86: "direction",
    0x88: "stall protection",
    0x8A: "CAN bitrate",
    0x8B: "CAN ID",
    0x8C: "respond / active",
    0x90: "home parameters",
    0x94: "noLimit home parameters",
    0x9B: "holding current",
    0x9E: "limit port remap",
}

# code -> (wanted bytes, how to write it)
STANDARD = {
    mks.SET_WORK_MODE: (bytes([mks.MODE_SR_VFOC]), lambda m: m.set_work_mode(mks.MODE_SR_VFOC)),
    mks.SET_WORKING_CURRENT: ((2000).to_bytes(2, "big"), lambda m: m.set_working_current(2000)),
    mks.SET_RESPOND: (b"\x01\x01", lambda m: m.set_respond(True, True)),
}


def read_all(motor: mks.Motor) -> dict[int, bytes]:
    return {code: motor.read_setting(code) for code in SETTINGS}


def show(before: dict[int, bytes], after: dict[int, bytes] | None = None) -> None:
    """Print the settings; with `after`, print both and mark what changed."""
    for code, name in SETTINGS.items():
        line = f"  {code:#04x} {name:26s} {before[code].hex(' ')}"
        if after is not None:
            changed = after[code] != before[code]
            line += f"  ->  {after[code].hex(' ')}" + ("   CHANGED" if changed else "")
        elif code in STANDARD:
            wanted = STANDARD[code][0]
            line += "   ok" if before[code] == wanted else f"   standard is {wanted.hex(' ')}"
        print(line)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--read-only", action="store_true", help="never write")
    args = parser.parse_args()

    refuse_if_other_controller_runs()
    stem = _free_stem("configure_motor")
    with Bus("can0", log_path=f"{stem}.can.csv") as bus:
        motor = mks.Motor(bus, CAN_ID)
        before = read_all(motor)
        print(f"settings of motor {CAN_ID} (logging to {stem}.can.csv):")
        show(before)
        wrong = [code for code, (wanted, _) in STANDARD.items() if before[code] != wanted]
        if not wrong:
            print("already the standard configuration; nothing written")
            return 0
        if args.read_only:
            print(f"{len(wrong)} setting(s) differ; --read-only, nothing written")
            return 1
        if motor.query_status() != 1:
            print("the motor is not at rest; nothing written")
            return 1
        for code in wrong:
            wanted, write = STANDARD[code]
            question = (
                f"write {SETTINGS[code]}: {before[code].hex(' ')} -> {wanted.hex(' ')} "
                "to the motor's flash? [y/N] "
            )
            if input(question).strip().lower() != "y":
                print("  skipped")
                continue
            write(motor)
            stored = motor.read_setting(code)
            if stored != wanted:
                raise RuntimeError(f"{SETTINGS[code]} reads back {stored.hex(' ')}")
            print("  written and read back")
        after = read_all(motor)
        print("before  ->  after:")
        show(before, after)
        return 0 if all(after[c] == STANDARD[c][0] for c in STANDARD) else 1


if __name__ == "__main__":
    sys.exit(main())
