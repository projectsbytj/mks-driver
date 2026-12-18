"""Bench question 3: with CanRSP off, which commands still get a reply?

Changes the motor's stored "respond / active" setting (0x8C), probes a set of
commands in each mode, and always restores respond=1, active=1 at the end. If
the restore cannot be confirmed, the script raises: set CanRSP = Enable on the
motor's screen before doing anything else.

In each mode a 1024-count move is also sent, and the external encoder shows
whether the motor obeyed it.

    python -m bench.q3_canrsp
"""

import sys
import time

from bench.session import bench_session
from mks_driver import motor as mks
from mks_driver.bus import ReplyTimeout

SET_RESPOND = 0x8C
READ_SETTING = 0x00
PROBES = [
    ("0x31 read encoder", 0x31, b""),
    ("0x32 read speed", 0x32, b""),
    ("0x34 read IO", 0x34, b""),
    ("0x39 read angle error", 0x39, b""),
    ("0x3E read protection", 0x3E, b""),
    ("0xF1 query status", 0xF1, b""),
    ("0xF3 enable", 0xF3, b"\x01"),
    ("0x00 read setting 0x8C", READ_SETTING, bytes([SET_RESPOND])),
]


def probe(s, cmd: int, payload: bytes, wait_s: float = 0.3) -> str:
    """Send one command; return its reply payloads as text, or "no reply"."""
    bus, can_id = s.motor.bus, s.motor.can_id
    # A setting read is answered under the code that was asked for.
    reply_cmd = payload[0] if cmd == READ_SETTING else cmd
    bus.drain(can_id, reply_cmd)
    bus.send(can_id, cmd, payload)
    try:
        first = bus.wait_reply(can_id, reply_cmd, wait_s)
    except ReplyTimeout:
        return "no reply"  # the thing being measured, not an error
    return first.payload.hex(" ")


def move_and_watch(s, target: int) -> str:
    """Send a move, then report its replies and what the external encoder saw."""
    bus, can_id = s.motor.bus, s.motor.can_id
    bus.drain(can_id, mks.MOVE_ABS_AXIS)
    before = s.encoder.latest().count
    s.send_move_abs(60, 10, target)
    s.wait_still(timeout_s=5.0) if _started(s, before) else None
    time.sleep(0.5)
    statuses = [f.payload[0] for f in bus.drain(can_id, mks.MOVE_ABS_AXIS)]
    return f"replies {statuses}, external encoder moved {s.encoder.latest().count - before:+d}"


def _started(s, before: int) -> bool:
    """True if the shaft leaves its position within 0.5 s."""
    end = time.monotonic() + 0.5
    while time.monotonic() < end:
        if abs(s.encoder.latest().count - before) > 5:
            return True
        time.sleep(0.01)
    return False


def main() -> int:
    with bench_session("q3_canrsp") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        try:
            targets = iter([s.start + 1024, s.start, s.start + 1024, s.start])
            for respond, active in ((1, 1), (0, 1), (1, 0), (0, 0)):
                setting = bytes([respond, active])
                print(f"\nrespond={respond} active={active}")
                print(f"  0x8C set command itself: {probe(s, SET_RESPOND, setting)}")
                for name, cmd, payload in PROBES:
                    print(f"  {name}: {probe(s, cmd, payload)}")
                print(f"  0xF5 move 1024 counts: {move_and_watch(s, next(targets))}")
        finally:
            # Restore even after a failure, and prove it by reading it back.
            probe(s, SET_RESPOND, b"\x01\x01")
            restored = probe(s, READ_SETTING, bytes([SET_RESPOND]))
            if restored != "01 01":
                raise RuntimeError(
                    f"CanRSP NOT restored (read back: {restored}). "
                    "Set CanRSP = Enable on the motor's screen."
                )
            print("\nrestored: respond=1 active=1 (read back 01 01)")
        s.return_to_start()
    return 0


if __name__ == "__main__":
    sys.exit(main())
