"""Check frame.py against the worked examples printed in the MKS CAN manual.

Examples are written as the manual prints them: CAN ID first, then the data.
Section numbers refer to the manual (file V1.0.6; its title page says V1.0.5).
"""

import pytest

from mks_driver import frame

# (manual frame, command, payload, where it is printed)
MANUAL_EXAMPLES = [
    ("01 30 31", 0x30, "", "7.3 read encoder (carry)"),
    ("01 30 00 00 00 01 29 EF 4A", 0x30, "00 00 00 01 29 EF", "7.3 reply"),
    ("00 FD 01 2C 64 00 0C 80 1A", 0xFD, "01 2C 64 00 0C 80", "5.2 broadcast"),
    ("01 FD 01 2C 64 00 0C 80 1B", 0xFD, "01 2C 64 00 0C 80", "5.2 slave ID"),
    ("50 FD 01 2C 64 00 0C 80 6A", 0xFD, "01 2C 64 00 0C 80", "5.2 group 0x50"),
    ("51 FD 01 2C 64 00 0C 80 6B", 0xFD, "01 2C 64 00 0C 80", "5.2 group 0x51"),
    ("01 F6 01 40 02 3A", 0xF6, "01 40 02", "6.4 forward, 320 RPM"),
    ("01 F6 81 40 02 BA", 0xF6, "81 40 02", "6.4 reverse, 320 RPM"),
    ("01 F6 00 00 02 F9", 0xF6, "00 00 02", "6.4 slow stop"),
    ("01 F6 00 00 00 F7", 0xF6, "00 00 00", "6.4 immediate stop"),
    ("01 F6 01 F8", 0xF6, "01", "7.4 reply"),
    ("01 FF C8 C8", 0xFF, "C8", "7.4 save speed mode"),
    ("01 FF 01 01", 0xFF, "01", "7.4 reply"),
    ("01 FD 01 40 02 00 FA 00 3B", 0xFD, "01 40 02 00 FA 00", "6.5 forward"),
    ("01 FD 81 40 02 00 FA 00 BB", 0xFD, "81 40 02 00 FA 00", "6.5 reverse"),
    ("01 FD 00 00 04 00 00 00 02", 0xFD, "00 00 04 00 00 00", "6.5 slow stop"),
    ("01 FD 00 00 00 00 00 00 FE", 0xFD, "00 00 00 00 00 00", "6.5 stop"),
    ("01 FD 01 40 05 09 C4 00 11", 0xFD, "01 40 05 09 C4 00", "7.5 step 1"),
    ("01 FD 81 40 08 30 D4 00 CB", 0xFD, "81 40 08 30 D4 00", "7.5 step 2"),
    ("01 FD 00 00 01 00 00 00 FF", 0xFD, "00 00 01 00 00 00", "7.5 step 3"),
    ("01 FD 01 FF", 0xFD, "01", "7.5 starting reply"),
    ("01 FD 02 00", 0xFD, "02", "7.5 complete reply (sum wraps to 00)"),
    ("01 FE 02 58 02 00 40 00 9B", 0xFE, "02 58 02 00 40 00", "6.6 to +0x4000"),
    ("01 FE 02 58 02 FF C0 00 1A", 0xFE, "02 58 02 FF C0 00", "6.6 to -0x4000"),
    ("01 FE 00 00 04 00 00 00 03", 0xFE, "00 00 04 00 00 00", "6.6 slow stop"),
    ("01 FE 00 00 00 00 00 00 FF", 0xFE, "00 00 00 00 00 00", "6.6 stop"),
    ("01 F4 02 58 02 00 40 00 91", 0xF4, "02 58 02 00 40 00", "6.7 by +0x4000"),
    ("01 F4 00 00 04 00 00 00 F9", 0xF4, "00 00 04 00 00 00", "6.7 slow stop"),
    ("01 F4 00 00 00 00 00 00 F5", 0xF4, "00 00 00 00 00 00", "6.7 stop"),
    ("01 F5 02 58 02 00 40 00 92", 0xF5, "02 58 02 00 40 00", "6.8 to +0x4000"),
    ("01 F5 02 58 02 FF C0 00 11", 0xF5, "02 58 02 FF C0 00", "6.8 to -0x4000"),
    ("01 F5 00 00 04 00 00 00 FA", 0xF5, "00 00 04 00 00 00", "6.8 slow stop"),
    ("01 F5 00 00 00 00 00 00 F6", 0xF5, "00 00 00 00 00 00", "6.8 stop"),
    # Printed as "CRC(xx)" in the command tables rather than as a full frame.
    ("01 31 32", 0x31, "", "5.1 read encoder (addition)"),
    ("01 32 33", 0x32, "", "5.1 read speed"),
    ("01 33 34", 0x33, "", "5.1 read pulses"),
    ("01 39 3A", 0x39, "", "5.1 read angle error"),
    ("01 3A 3B", 0x3A, "", "5.1 read En pin"),
    ("01 3B 3C", 0x3B, "", "5.1 read zero status"),
    ("01 3D 3E", 0x3D, "", "5.1 release protection"),
    ("01 3E 3F", 0x3E, "", "5.1 read protection"),
    ("01 80 00 81", 0x80, "00", "5.2 calibrate"),
    ("01 91 92", 0x91, "", "5.4 go home"),
    ("01 92 93", 0x92, "", "5.4 set zero"),
    ("01 3F 40", 0x3F, "", "5.6 restore defaults"),
    ("01 F1 F2", 0xF1, "", "6.2 query status"),
]

# Misprints: the checksum in the manual disagrees with the manual's own rule.
# (frame as printed, correct checksum, where it is printed)
MANUAL_MISPRINTS = [
    ("01 34 3B", 0x35, "5.1 read IO; 3B looks copied from the 0x3A table"),
    ("01 F4 02 58 02 FF C0 00 09", 0x10, "6.7 relative move by -0x4000"),
]


def split(text: str) -> tuple[int, bytes]:
    """Split a frame as printed in the manual into (CAN ID, data bytes)."""
    raw = bytes.fromhex(text)
    return raw[0], raw[1:]


@pytest.mark.parametrize(
    "text, cmd, payload, where", MANUAL_EXAMPLES, ids=[e[3] for e in MANUAL_EXAMPLES]
)
def test_manual_examples(text, cmd, payload, where):
    can_id, data = split(text)
    payload = bytes.fromhex(payload)
    assert frame.build_frame(can_id, cmd, payload) == data
    assert frame.parse_frame(can_id, data) == frame.Frame(can_id, cmd, payload)


@pytest.mark.parametrize(
    "text, correct, where", MANUAL_MISPRINTS, ids=[e[2] for e in MANUAL_MISPRINTS]
)
def test_manual_misprints(text, correct, where):
    can_id, data = split(text)
    with pytest.raises(frame.ChecksumError):
        frame.parse_frame(can_id, data)
    assert frame.build_frame(can_id, data[0], data[1:-1])[-1] == correct


def test_move_payload_from_numbers():
    """Build the 0xF5 example from its meaning: 600 RPM, acc 2, axis +/-0x4000."""
    for target, text in [
        (0x4000, "01 F5 02 58 02 00 40 00 92"),
        (-0x4000, "01 F5 02 58 02 FF C0 00 11"),
    ]:
        payload = frame.pack_uint(600, 2) + bytes([2]) + frame.pack_int24(target)
        can_id, data = split(text)
        assert frame.build_frame(can_id, 0xF5, payload) == data


def test_int48_manual_values():
    """Section 5.1: 0x3FF0 plus/minus one turn (0x4000) on the 0x31 value."""
    assert frame.unpack_int48(bytes.fromhex("00 00 00 00 7F F0")) == 0x3FF0 + 0x4000
    assert frame.unpack_int48(bytes.fromhex("FF FF FF FF FF F0")) == 0x3FF0 - 0x4000


@pytest.mark.parametrize(
    "pack, unpack, bits",
    [
        (frame.pack_int24, frame.unpack_int24, 24),
        (frame.pack_int48, frame.unpack_int48, 48),
    ],
)
def test_signed_limits(pack, unpack, bits):
    low, high = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    for value in (low, -1, 0, 1, high):
        assert unpack(pack(value)) == value
    for value in (low - 1, high + 1):
        with pytest.raises(OverflowError):
            pack(value)


def test_unsigned_rejects_negative_and_overflow():
    assert frame.unpack_uint(frame.pack_uint(3000, 2), 2) == 3000
    for value in (-1, 0x10000):
        with pytest.raises(OverflowError):
            frame.pack_uint(value, 2)


def test_unpack_rejects_wrong_length():
    with pytest.raises(frame.FrameError):
        frame.unpack_int48(b"\x00" * 5)


def test_checksum_uses_low_byte_of_large_ids():
    assert frame.checksum(0x7FF, b"\x31") == (0xFF + 0x31) & 0xFF


@pytest.mark.parametrize(
    "can_id, cmd, payload",
    [(0x800, 0x31, b""), (-1, 0x31, b""), (1, 0x100, b""), (1, 0x31, b"\x00" * 7)],
)
def test_build_rejects_impossible_frames(can_id, cmd, payload):
    with pytest.raises(frame.FrameError):
        frame.build_frame(can_id, cmd, payload)


@pytest.mark.parametrize("data", [b"", b"\x31", b"\x00" * 9])
def test_parse_rejects_bad_length(data):
    with pytest.raises(frame.FrameError):
        frame.parse_frame(1, data)
