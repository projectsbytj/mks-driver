"""One MKS SERVO42D on a CAN bus: one method per command, raw units only.

Units are the motor's own:
    position  encoder counts, 16384 per motor revolution (see units.py)
    speed     0..3000, the manual's "RPM" (true at 16/32/64 subdivisions)
    acc       0..255; LARGER is a FASTER ramp, and 0 means no ramp at all

Rules this class follows:

* Each method sends exactly one frame. Nothing is cached or retried.
* A reply status of 0 raises MotorError. A missing reply raises ReplyTimeout.
* Before sending, a method checks that no unread reply to the same command is
  waiting. Replies can only be told apart by their command code, so a leftover
  reply would otherwise be taken as the answer to the new request. Take
  leftovers on purpose with wait_done() or bus.drain().

Replies to moves, as measured on firmware V1.0.6 (FINDINGS.md, question 2):

* Every move or stop command is answered within 1-2 ms with status 1
  (starting), even if there is no distance to cover.
* Status 2 (complete) follows when the motor comes to rest at the target.
* A move that is replaced by a new command before it finishes never sends a
  completion. There are no abort frames. Only the last command completes.

The move methods return the first status; wait_done() returns the second. By
default they refuse to send while an earlier reply is unread. Pass replace=True
to replace a running move; see _move() for exactly what that does.
"""

from __future__ import annotations

from mks_driver import frame
from mks_driver.bus import Bus

# Command codes, named as in the manual.
READ_ENCODER = 0x31
READ_IO = 0x34
QUERY_STATUS = 0xF1
ENABLE = 0xF3
MOVE_ABS_AXIS = 0xF5
SPEED_MODE = 0xF6
EMERGENCY_STOP = 0xF7

MAX_SPEED = 3000
MAX_ACC = 255

# Status byte of a move or stop reply (0xF4, 0xF5, 0xF6, 0xFD, 0xFE).
STATUS_FAIL = 0
STATUS_STARTING = 1
STATUS_COMPLETE = 2
STATUS_END_LIMIT = 3


class MotorError(RuntimeError):
    """The motor answered, and the answer was a failure or made no sense."""


class Motor:
    """A motor at one CAN ID.

    Args:
        bus: an open Bus.
        can_id: the motor's address (CanID on its screen).
        timeout_s: how long to wait for the immediate reply to a command.
    """

    def __init__(self, bus: Bus, can_id: int, timeout_s: float = 0.5):
        self.bus = bus
        self.can_id = can_id
        self.timeout_s = timeout_s

    # ---------------- Escape hatch ----------------

    def send_raw(self, cmd: int, payload: bytes = b"") -> frame.Frame:
        """Send any command and return its first reply, exactly as received.

        No status check is done here, because not every reply has a status byte.
        """
        unread = self.bus.pending(self.can_id, cmd)
        if unread:
            raise MotorError(
                f"{unread} unread reply(s) to command {cmd:#04x}; take them with "
                "wait_done() or bus.drain() before sending it again"
            )
        self.bus.send(self.can_id, cmd, payload)
        return self.bus.wait_reply(self.can_id, cmd, self.timeout_s)

    # ---------------- Reads ----------------

    def read_encoder(self) -> int:
        """Return the accumulated encoder position in counts (0x31, int48)."""
        reply = self.send_raw(READ_ENCODER)
        return frame.unpack_int48(reply.payload)

    def read_io(self) -> int:
        """Return the IO port byte (0x34): bit 0 = IN_1, the limit switch input.

        Bits 1 to 3 are IN_2, OUT_1 and OUT_2, which the 42D does not have.
        """
        return _one_byte(self.send_raw(READ_IO))

    def query_status(self) -> int:
        """Return the motion state (0xF1).

        1 stopped, 2 speeding up, 3 slowing down, 4 full speed, 5 homing,
        6 calibrating. A reply of 0 ("query fail") raises MotorError.
        """
        return self._status(self.send_raw(QUERY_STATUS))

    # ---------------- Enable and stop ----------------

    def enable(self, on: bool) -> None:
        """Energise the motor (True) or release the shaft (False) (0xF3)."""
        self._status(self.send_raw(ENABLE, bytes([1 if on else 0])))

    def emergency_stop(self) -> None:
        """Stop at once, with no ramp (0xF7).

        The frame is sent even if an old 0xF7 reply is unread, because a stop
        must never be refused.
        """
        self.bus.send(self.can_id, EMERGENCY_STOP)
        self._status(self.bus.wait_reply(self.can_id, EMERGENCY_STOP, self.timeout_s))

    # ---------------- Position: absolute move by axis ----------------

    def move_abs(self, speed: int, acc: int, target: int, *, replace: bool = False) -> int:
        """Start a move to an absolute encoder position (0xF5).

        Args:
            speed: 0..3000. Speed 0 is the stop form; use stop_move_abs() for it.
            acc: 0..255.
            target: encoder counts, signed 24 bits (about +/-512 revolutions).
            replace: allow this command to replace a move that may still be
                running, or whose completion has not been read. See _move().

        Returns the immediate status, 1 (starting). Use wait_done() for the end
        of the motion.
        """
        _check_speed_acc(speed, acc)
        payload = frame.pack_uint(speed, 2) + bytes([acc]) + frame.pack_int24(target)
        return self._move(MOVE_ABS_AXIS, payload, replace)

    def stop_move_abs(self, acc: int) -> int:
        """Stop a 0xF5 move: ramp down with `acc`, or stop at once if acc is 0.

        This is the manual's stop form: speed 0 and target 0. Returns the
        immediate status, 1. wait_done() then returns 2 once the motor is at
        rest; the stopped move sends no completion of its own.
        """
        return self.move_abs(0, acc, 0, replace=True)

    # ---------------- Speed mode ----------------

    def run_speed(self, dir_bit: int, speed: int, acc: int, *, replace: bool = False) -> int:
        """Run at a constant speed until stopped (0xF6).

        Args:
            dir_bit: 0 or 1, sent as bit 7 of the first payload byte. Measured:
                1 makes the encoder count up, 0 down. (The manual's "0 = CCW"
                contradicts its own encoder examples.)
            speed: 0..3000. Speed 0 is the stop form; use stop_speed() for it.
            acc: 0..255.
            replace: as for move_abs().

        Returns the immediate status, 1. No completion follows: the motor does
        not stop by itself.
        """
        if dir_bit not in (0, 1):
            raise ValueError(f"dir_bit must be 0 or 1, got {dir_bit}")
        _check_speed_acc(speed, acc)
        # 12-bit speed: high 4 bits share a byte with the direction bit.
        payload = bytes([(dir_bit << 7) | (speed >> 8), speed & 0xFF, acc])
        return self._move(SPEED_MODE, payload, replace)

    def stop_speed(self, acc: int) -> int:
        """Stop speed mode: ramp down with `acc`, or stop at once if acc is 0.

        Returns the immediate status, 1. wait_done() then returns 2 at rest.
        """
        return self.run_speed(0, 0, acc, replace=True)

    # ---------------- Waiting for the end of a motion ----------------

    def wait_done(self, cmd: int, timeout_s: float) -> int:
        """Wait for the next reply to a move command and return its status.

        Returns 2 (complete) or 3 (stopped by an end limit). Status 0 raises
        MotorError. Any other value is returned as it is.

        Raises ReplyTimeout if no reply arrives. The motor may still be moving.
        """
        return self._status(self.bus.wait_reply(self.can_id, cmd, timeout_s))

    # ---------------- Internals ----------------

    def _move(self, cmd: int, payload: bytes, replace: bool) -> int:
        """Send a move or stop command and return its acknowledgement status.

        With replace=False this is send_raw(): it refuses while a reply is
        unread.

        With replace=True, in this order:
        1. Unread replies to `cmd` are taken first. They can only be
           completions of earlier moves, so each must be 2 or 3; a status 0
           raises MotorError, and nothing is sent.
        2. The command is sent.
        3. The next reply is the acknowledgement. One exception is allowed for:
           an earlier move may complete in the same millisecond, so that its
           status 2 arrives first. Then one more reply is read. This was not
           seen in 21 attempts to provoke it, but the timing allows it.
        """
        if not replace:
            return self._status(self.send_raw(cmd, payload))
        for earlier in self.bus.drain(self.can_id, cmd):
            if self._status(earlier) not in (STATUS_COMPLETE, STATUS_END_LIMIT):
                raise MotorError(f"unexpected unread status {earlier.payload[0]} for {cmd:#04x}")
        self.bus.send(self.can_id, cmd, payload)
        status = self._status(self.bus.wait_reply(self.can_id, cmd, self.timeout_s))
        if status == STATUS_COMPLETE:
            status = self._status(self.bus.wait_reply(self.can_id, cmd, self.timeout_s))
        if status != STATUS_STARTING:
            raise MotorError(f"expected status 1 for {cmd:#04x}, got {status}")
        return status

    def _status(self, reply: frame.Frame) -> int:
        status = _one_byte(reply)
        if status == STATUS_FAIL:
            raise MotorError(f"motor {self.can_id} reported failure for {reply.cmd:#04x}")
        return status


def _one_byte(reply: frame.Frame) -> int:
    if len(reply.payload) != 1:
        raise MotorError(
            f"expected a 1-byte reply to {reply.cmd:#04x}, got {reply.payload.hex(' ')}"
        )
    return reply.payload[0]


def _check_speed_acc(speed: int, acc: int) -> None:
    if not 0 <= speed <= MAX_SPEED:
        raise ValueError(f"speed must be 0..{MAX_SPEED}, got {speed}")
    if not 0 <= acc <= MAX_ACC:
        raise ValueError(f"acc must be 0..{MAX_ACC}, got {acc}")
