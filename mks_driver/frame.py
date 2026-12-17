"""Build and parse MKS SERVO42D CAN frames. Pure functions: no I/O, no state.

Every MKS command and reply is ONE standard CAN frame (11-bit ID, 8 bytes at most):

    CAN ID        data[0]     data[1 .. n-2]     data[n-1]
    motor address command     payload            checksum

* The motor replies with its own address as the CAN ID and echoes the command
  byte, so (CAN ID, command) is all there is to match a reply to a request.
  The frame does not say which of two identical commands it answers.
* The manual calls the checksum "CRC", but it is a plain sum: the CAN ID plus
  every data byte before it, keeping the low 8 bits.
* All multi-byte integers are big-endian. Signed ones are two's complement.

The manual prints frames with the CAN ID first. "01 F5 02 58 02 00 40 00 92"
means CAN ID 0x01 carrying the data F5 02 58 02 00 40 00 92. The ID is not one
of the 8 data bytes, although it IS included in the checksum.
"""

from __future__ import annotations

from dataclasses import dataclass

MAX_CAN_ID = 0x7FF  # standard 11-bit identifier; 0 is the MKS broadcast address
MAX_DATA_BYTES = 8  # classic CAN limit
MAX_PAYLOAD_BYTES = MAX_DATA_BYTES - 2  # the command and checksum use one each


class FrameError(ValueError):
    """The bytes are not a valid MKS frame (wrong length, or an impossible ID)."""


class ChecksumError(FrameError):
    """The frame has a plausible shape, but its checksum does not match."""


@dataclass(frozen=True)
class Frame:
    """A decoded frame whose checksum has already been verified."""

    can_id: int
    cmd: int
    payload: bytes


# ---------------- Integer packing ----------------
#
# int.to_bytes() already raises OverflowError for a value that does not fit. The
# wrappers exist to name the widths the protocol uses, and to check the length
# when unpacking: int.from_bytes() would accept a short slice and silently
# return a wrong number.


def pack_uint(value: int, size: int) -> bytes:
    """Pack an unsigned integer into `size` big-endian bytes."""
    return value.to_bytes(size, "big", signed=False)


def pack_int(value: int, size: int) -> bytes:
    """Pack a signed integer into `size` big-endian two's-complement bytes."""
    return value.to_bytes(size, "big", signed=True)


def unpack_uint(data: bytes, size: int) -> int:
    """Unpack exactly `size` big-endian bytes as an unsigned integer."""
    _check_size(data, size)
    return int.from_bytes(data, "big", signed=False)


def unpack_int(data: bytes, size: int) -> int:
    """Unpack exactly `size` big-endian bytes as a signed integer."""
    _check_size(data, size)
    return int.from_bytes(data, "big", signed=True)


def pack_int24(value: int) -> bytes:
    """Pack a 0xF4/0xF5/0xFE move target (signed 24-bit).

    24 bits limit a target to about +/-512 motor revolutions, while the encoder
    reading (int48) can go far beyond that.
    """
    return pack_int(value, 3)


def unpack_int24(data: bytes) -> int:
    """Unpack a signed 24-bit move target."""
    return unpack_int(data, 3)


def pack_int48(value: int) -> bytes:
    """Pack a signed 48-bit encoder value (used to build test replies)."""
    return pack_int(value, 6)


def unpack_int48(data: bytes) -> int:
    """Unpack the signed 48-bit accumulated encoder value of a 0x31 reply."""
    return unpack_int(data, 6)


def _check_size(data: bytes, size: int) -> None:
    if len(data) != size:
        raise FrameError(f"expected {size} bytes, got {len(data)}: {data.hex(' ')}")


# ---------------- Frames ----------------


def checksum(can_id: int, body: bytes) -> int:
    """Return the MKS checksum of `body` (command + payload) sent to `can_id`."""
    return (can_id + sum(body)) & 0xFF


def build_frame(can_id: int, cmd: int, payload: bytes = b"") -> bytes:
    """Return the CAN data bytes for a command: [cmd][payload][checksum].

    The CAN ID is not part of the result, because the CAN adapter sends it
    separately. It is an argument only because the checksum covers it.
    """
    _check_can_id(can_id)
    if not 0 <= cmd <= 0xFF:
        raise FrameError(f"command must be one byte, got {cmd:#x}")
    if len(payload) > MAX_PAYLOAD_BYTES:
        raise FrameError(
            f"payload is {len(payload)} bytes; at most {MAX_PAYLOAD_BYTES} fit"
        )
    body = bytes([cmd]) + payload
    return body + bytes([checksum(can_id, body)])


def parse_frame(can_id: int, data: bytes) -> Frame:
    """Verify and split the data bytes of a CAN frame.

    Raises:
        FrameError: the ID or the length is impossible for an MKS frame.
        ChecksumError: the checksum is wrong. CAN has its own hardware CRC, so
            this points to a foreign device on the bus or a wrong assumption
            about the protocol rather than to line noise.
    """
    _check_can_id(can_id)
    if not 2 <= len(data) <= MAX_DATA_BYTES:
        raise FrameError(
            f"an MKS frame has 2 to {MAX_DATA_BYTES} data bytes, got {len(data)}"
        )
    body, received = bytes(data[:-1]), data[-1]
    expected = checksum(can_id, body)
    if received != expected:
        raise ChecksumError(
            f"checksum {received:#04x}, expected {expected:#04x} "
            f"(ID {can_id:#05x}, data {bytes(data).hex(' ')})"
        )
    return Frame(can_id=can_id, cmd=body[0], payload=body[1:])


def _check_can_id(can_id: int) -> None:
    if not 0 <= can_id <= MAX_CAN_ID:
        raise FrameError(f"CAN ID must be 0..{MAX_CAN_ID:#x}, got {can_id:#x}")
