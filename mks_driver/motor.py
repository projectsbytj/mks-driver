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
READ_SETTING = 0x00
READ_ENCODER = 0x31
READ_SPEED = 0x32
READ_IO = 0x34
READ_ANGLE_ERROR = 0x39
RELEASE_PROTECTION = 0x3D
READ_PROTECTION = 0x3E
SET_WORK_MODE = 0x82
SET_WORKING_CURRENT = 0x83
SET_PROTECTION = 0x88
SET_RESPOND = 0x8C
SET_HOME_PARAMS = 0x90
GO_HOME = 0x91
SET_ZERO = 0x92
SET_NOLIMIT_HOME = 0x94
QUERY_STATUS = 0xF1
ENABLE = 0xF3
MOVE_ABS_AXIS = 0xF5
SPEED_MODE = 0xF6
EMERGENCY_STOP = 0xF7

MAX_SPEED = 3000
MAX_ACC = 255
MAX_CURRENT_MA = 3000  # SERVO42D; the 57D allows 5200
ANGLE_ERROR_PER_REV = 51200  # unit of read_angle_error()

# Work modes (0x82). Only the SR_ modes accept motion commands over CAN.
MODE_CR_OPEN, MODE_CR_CLOSE, MODE_CR_VFOC = 0, 1, 2
MODE_SR_OPEN, MODE_SR_CLOSE, MODE_SR_VFOC = 3, 4, 5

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

    def read_speed(self) -> int:
        """Return the motor's own speed reading in RPM (0x32, int16).

        The sign follows the encoder: positive while the count goes up.
        """
        return frame.unpack_int(self._payload(self.send_raw(READ_SPEED), 2), 2)

    def read_angle_error(self) -> int:
        """Return commanded angle minus real angle (0x39, int32).

        The unit is 1/51200 of a revolution (ANGLE_ERROR_PER_REV), which is
        NOT the encoder's unit. About 142 per degree.
        """
        return frame.unpack_int(self._payload(self.send_raw(READ_ANGLE_ERROR), 4), 4)

    def read_protection(self) -> bool:
        """Return True if stall protection has tripped (0x3E).

        Always False while the Protect setting is off.
        """
        return _flag(self.send_raw(READ_PROTECTION))

    def release_protection(self) -> None:
        """Clear a tripped stall protection (0x3D). Raises MotorError on status 0.

        Measured: the motor answers 0 when there is nothing to release, so
        call this only after read_protection() returned True.
        """
        self._status(self.send_raw(RELEASE_PROTECTION))

    def read_setting(self, code: int) -> bytes:
        """Return a stored setting as raw bytes (0x00 + the setting's command code).

        The bytes have the same layout as the payload of the command that sets
        it, e.g. read_setting(SET_WORKING_CURRENT) returns 2 bytes of mA.

        The reply carries the setting's code, not 0x00, as its command byte. A
        setting that cannot be read answers FF FF, which raises MotorError.
        """
        unread = self.bus.pending(self.can_id, code)
        if unread:
            raise MotorError(f"{unread} unread reply(s) to command {code:#04x}")
        self.bus.send(self.can_id, READ_SETTING, bytes([code]))
        reply = self.bus.wait_reply(self.can_id, code, self.timeout_s)
        if reply.payload == b"\xff\xff":
            raise MotorError(f"setting {code:#04x} cannot be read")
        return reply.payload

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

        Measured: a motor that is already at rest answers status 0, which
        raises MotorError like any status 0. And after fast streaming one
        emergency stop may not hold: the motor can start a command it kept from
        the stream (FINDINGS.md, question 7). Send it again while the motor is
        still moving.
        """
        self.bus.send(self.can_id, EMERGENCY_STOP)
        self._status(self.bus.wait_reply(self.can_id, EMERGENCY_STOP, self.timeout_s))

    # ---------------- Homing ----------------

    def set_home_params(
        self, trig_high: bool, dir_ccw: bool, speed: int, end_limit: bool
    ) -> None:
        """Store the limit-switch homing settings (0x90). Writes flash.

        Args:
            trig_high: the level of IN_1 that means "switch pressed"
                (True = high, False = low). "HmTrig" on the screen.
            dir_ccw: the manual's homeDir bit (False = "CW", True = "CCW").
                Measured: True homes towards NEGATIVE counts, which is
                clockwise seen from the shaft end, so the manual's names are
                the wrong way round for this motor.
            speed: homing speed, 0..3000, same unit as move speeds.
            end_limit: True makes the switch an end limit as well. Measured:
                the shaft is then released after homing, and a move into the
                pressed switch ends with status 3 without moving. Later moves
                were not consistent (FINDINGS.md, homing), so prefer False and
                limit the range in software. A go_home() is needed after
                changing this.

        The last byte of the command (homing mode) is always sent as 0, "use
        the limit switch". Homing against a hard stop is not offered here; use
        send_raw() for it.
        """
        if not 0 <= speed <= MAX_SPEED:
            raise ValueError(f"speed must be 0..{MAX_SPEED}, got {speed}")
        payload = (
            bytes([int(trig_high), int(dir_ccw)])
            + frame.pack_uint(speed, 2)
            + bytes([int(end_limit), 0])
        )
        self._status(self.send_raw(SET_HOME_PARAMS, payload))

    def go_home(self) -> int:
        """Start homing (0x91) and return the status of the first reply.

        The motor turns in the stored direction until IN_1 reaches the stored
        level, stops, and two seconds later makes that position zero. THIS
        MOVE HAS NO TARGET: nothing but the switch ends it, so the caller must
        watch it and be ready to send emergency_stop().

        Returns 1 (started). Take the end of homing with
        wait_done(GO_HOME, timeout): 2 means homed. Status 0 raises MotorError.

        Measured on the bench (FINDINGS.md, homing):
        * If the switch is already pressed, the motor first backs off by HALF
          A REVOLUTION, far beyond where the switch releases, then homes.
        * An emergency stop during that back-off leaves the motor unable to
          finish moves or to home until it is power-cycled.
        * About 1 run in 40 ended without the status 2 reply although homing
          had finished. query_status() leaving 5 shows the end as well.
        """
        return self._status(self.send_raw(GO_HOME))

    def set_zero(self) -> None:
        """Make the current position the zero of the encoder count (0x92).

        The motor does not move. Afterwards read_encoder() counts from here, and
        move_abs() targets are measured from here. Call it at rest. Any position
        the caller remembered from before is no longer valid.
        """
        self._status(self.send_raw(SET_ZERO))

    def set_nolimit_home_params(self, return_counts: int, milliamps: int) -> None:
        """Store the settings for homing against a hard stop (0x94). Writes flash.

        NOT SENT TO THE REAL MOTOR YET: built from the manual's layout only.

        Args:
            return_counts: how far the motor backs away from the stop before it
                sets zero, in encoder counts (0x4000 = one revolution).
            milliamps: the current used while it pushes against the stop.
        """
        if not 0 <= return_counts <= 0xFFFFFFFF:
            raise ValueError(f"return_counts must fit 32 bits, got {return_counts}")
        if not 0 <= milliamps <= MAX_CURRENT_MA:
            raise ValueError(f"current must be 0..{MAX_CURRENT_MA} mA, got {milliamps}")
        payload = frame.pack_uint(return_counts, 4) + frame.pack_uint(milliamps, 2)
        self._status(self.send_raw(SET_NOLIMIT_HOME, payload))

    # ---------------- Settings stored in the motor ----------------
    #
    # These WRITE TO THE MOTOR'S FLASH: the value survives a power cycle
    # and changes how the motor behaves for every program that uses it.

    def set_working_current(self, milliamps: int) -> None:
        """Store the working current, "Ma" on the screen (0x83). Writes flash.

        In the vFOC modes this is the upper limit; the motor draws what it needs.
        """
        if not 0 <= milliamps <= MAX_CURRENT_MA:
            raise ValueError(f"current must be 0..{MAX_CURRENT_MA} mA, got {milliamps}")
        self._status(self.send_raw(SET_WORKING_CURRENT, frame.pack_uint(milliamps, 2)))

    def set_protection(self, on: bool) -> None:
        """Store stall protection on or off, "Protect" (0x88). Writes flash.

        When on, the motor releases the shaft if it detects that it is blocked.
        It then refuses to move until release_protection() is sent.
        """
        self._status(self.send_raw(SET_PROTECTION, bytes([int(on)])))

    def set_respond(self, respond: bool, active: bool) -> None:
        """Store which replies motion commands get, "CanRSP" (0x8C). Writes flash.

        Measured (FINDINGS.md, question 3):
            respond, active   status 1 at once, status 2 at the end (default)
            respond only      status 1 only
            respond off       no reply to motion commands at all
        Reads are answered in every case. With respond off, this command gets
        no reply either, so it raises ReplyTimeout although the setting was
        stored; confirm with read_setting(SET_RESPOND).
        """
        self._status(self.send_raw(SET_RESPOND, bytes([int(respond), int(active)])))

    def set_work_mode(self, mode: int) -> None:
        """Store the work mode, "Mode" (0x82). Writes flash.

        Motion commands over CAN need one of the SR_ modes (3 to 5). Putting
        the motor in a CR_ mode hands it to the step/dir pins.
        """
        if not 0 <= mode <= 5:
            raise ValueError(f"mode must be 0..5, got {mode}")
        self._status(self.send_raw(SET_WORK_MODE, bytes([mode])))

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

    def _payload(self, reply: frame.Frame, size: int) -> bytes:
        if len(reply.payload) != size:
            raise MotorError(
                f"expected {size} data bytes in the reply to {reply.cmd:#04x}, "
                f"got {reply.payload.hex(' ')}"
            )
        return reply.payload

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


def _flag(reply: frame.Frame) -> bool:
    value = _one_byte(reply)
    if value not in (0, 1):
        raise MotorError(f"expected 0 or 1 in the reply to {reply.cmd:#04x}, got {value}")
    return bool(value)


def _check_speed_acc(speed: int, acc: int) -> None:
    if not 0 <= speed <= MAX_SPEED:
        raise ValueError(f"speed must be 0..{MAX_SPEED}, got {speed}")
    if not 0 <= acc <= MAX_ACC:
        raise ValueError(f"acc must be 0..{MAX_ACC}, got {acc}")
