"""Phase 2 bring-up: send read-only requests and print the decoded replies.

Cannot move the motor or change a setting: every command code is checked against
READ_ONLY before it is sent. Uses python-can directly, because bus.py does not
exist yet.

    python -m bench.read_only_check
"""

from __future__ import annotations

import sys
import time

import can

from mks_driver import frame

CAN_ID = 1
TIMEOUT_S = 0.5

# code: (name, payload bytes in the reply). From section 5.1 and 6.2 of the manual.
READ_ONLY = {
    0x30: ("encoder, carry form", 6),
    0x31: ("encoder, added-up form", 6),
    0x32: ("speed", 2),
    0x33: ("pulses received", 4),
    0x34: ("IO ports", 1),
    0x39: ("shaft angle error", 4),
    0x3A: ("En pin", 1),
    0x3B: ("power-on zero status", 1),
    0x3E: ("stall protection state", 1),
    0xF1: ("motor status", 1),
}
# Settings readable with "00 <code>" on firmware V1.0.6 or later (section 5.9).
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
READ_SETTING = 0x00


def request(bus: can.BusABC, cmd: int, payload: bytes = b"") -> list[frame.Frame]:
    """Send one read request and return every reply seen within TIMEOUT_S."""
    if cmd not in READ_ONLY and not (cmd == READ_SETTING and payload[0] in SETTINGS):
        raise ValueError(f"command {cmd:#04x} is not on the read-only list")
    data = frame.build_frame(CAN_ID, cmd, payload)
    bus.send(can.Message(arbitration_id=CAN_ID, data=data, is_extended_id=False))
    print(f"{time.monotonic_ns()} TX {CAN_ID:03X}#{data.hex(' ')}")
    replies = []
    end = time.monotonic() + TIMEOUT_S
    while (message := bus.recv(max(0.0, end - time.monotonic()))) is not None:
        print(f"{time.monotonic_ns()} RX {message.arbitration_id:03X}#{message.data.hex(' ')}")
        replies.append(frame.parse_frame(message.arbitration_id, bytes(message.data)))
        if len(replies) == 1:
            end = time.monotonic() + 0.05  # then listen briefly for extra frames
    if not replies:
        raise TimeoutError(f"no reply to {cmd:#04x} {payload.hex()}")
    return replies


def main() -> int:
    with can.Bus(interface="socketcan", channel="can0") as bus:
        for cmd, (name, size) in READ_ONLY.items():
            for reply in request(bus, cmd):
                note = "" if len(reply.payload) == size else f"  <-- expected {size} bytes"
                print(f"    {name}: cmd {reply.cmd:#04x} payload {reply.payload.hex(' ')}{note}")
        for code, name in SETTINGS.items():
            for reply in request(bus, READ_SETTING, bytes([code])):
                print(f"    {name}: cmd {reply.cmd:#04x} payload {reply.payload.hex(' ')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
