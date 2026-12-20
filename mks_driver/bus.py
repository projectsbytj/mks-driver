"""CAN bus access: one background reader thread, a frame log and reply queues.

What this module does, and nothing more:

* send() transmits one MKS frame.
* A reader thread receives every frame on the bus, checks its checksum and files
  it in a queue chosen by (CAN ID, command code). An MKS reply carries no other
  information that could match it to a request.
* wait_reply() takes the oldest frame from one queue, or raises ReplyTimeout.
* Every frame, sent or received, is written to a CSV log with the host's
  time.monotonic_ns(), the same clock the encoder reader uses.

Nothing is retried, dropped or reordered. Frames that nobody waits for stay in
their queue until someone takes them with wait_reply() or drain().

One exception, and only if asked for: with drop_bad_checksums=True a received
frame whose checksum is wrong is logged, counted and thrown away, instead of
stopping the reader. Whoever waited for that reply gets a ReplyTimeout and can
see from bad_checksum_count why. A program that must keep running (a robot's
control loop) needs this; a bench test that wants to notice everything does not.

The motor answers on its own CAN ID, so a request and its reply look alike apart
from their direction. This program does not receive its own frames, but it would
see the requests of ANOTHER program on the bus and file them as replies. Only
one program may talk to the motor.
"""

from __future__ import annotations

import threading
import time
from collections import defaultdict, deque
from pathlib import Path

import can

from mks_driver import frame


class BusError(RuntimeError):
    """The reader thread stopped, or the bus delivered something impossible."""


class ReplyTimeout(TimeoutError):
    """No reply arrived in time."""


class Bus:
    """A CAN interface with a reader thread. Use it as a context manager.

    Args:
        channel: SocketCAN interface name.
        log_path: CSV file for the frame log. Required, because every frame must
            be logged. An existing file is never overwritten.
        can_bus: an already open python-can bus to use instead of `channel`.
            Tests pass a fake here to replay recorded frames.
        drop_bad_checksums: False (the default): a received frame with a wrong
            checksum stops the reader, and every later call raises BusError.
            True: such a frame is logged, counted in bad_checksum_count and
            dropped; the reader keeps running.
    """

    def __init__(
        self,
        channel: str = "can0",
        *,
        log_path: str | Path,
        can_bus: can.BusABC | None = None,
        drop_bad_checksums: bool = False,
    ):
        self._drop_bad_checksums = drop_bad_checksums
        #: Frames dropped because of a wrong checksum (drop_bad_checksums=True).
        self.bad_checksum_count = 0
        #: The most recent such frame, as "ID 0x001, data ..", for error messages.
        self.last_bad_frame = ""
        self._log = open(log_path, "x", encoding="ascii")
        self._log.write("mono_ns,dir,can_id,data\n")
        self._log_lock = threading.Lock()
        try:
            self._can = can_bus or can.Bus(interface="socketcan", channel=channel)
        except BaseException:
            self._log.close()
            raise
        # Guards the queues and the error, and wakes waiting callers.
        self._changed = threading.Condition()
        self._queues: dict[tuple[int, int], deque[frame.Frame]] = defaultdict(deque)
        self._error: BaseException | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="can-reader", daemon=True)
        self._thread.start()

    def __enter__(self) -> Bus:
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()

    def close(self) -> None:
        """Stop the reader thread, then close the interface and the log."""
        self._stop.set()
        self._thread.join(timeout=2.0)
        if self._thread.is_alive():
            raise BusError("the reader thread did not stop")
        self._can.shutdown()
        self._log.close()

    # ---------------- Sending ----------------

    def send(self, can_id: int, cmd: int, payload: bytes = b"") -> int:
        """Send one frame. Return the monotonic_ns time written to the log."""
        data = frame.build_frame(can_id, cmd, payload)
        self._raise_if_failed()
        # Stamped before the send, so a TX never appears later than its reply.
        sent_ns = self._write_log("TX", can_id, data)
        self._can.send(can.Message(arbitration_id=can_id, data=data, is_extended_id=False))
        return sent_ns

    # ---------------- Receiving ----------------

    def wait_reply(self, can_id: int, cmd: int, timeout_s: float) -> frame.Frame:
        """Take the oldest unread frame with this ID and command code.

        Raises:
            ReplyTimeout: none arrived within timeout_s.
            BusError: the reader thread has stopped.
        """
        key = (can_id, cmd)
        with self._changed:
            self._changed.wait_for(lambda: self._error or self._queues[key], timeout_s)
            self._raise_if_failed()
            if not self._queues[key]:
                raise ReplyTimeout(
                    f"no reply to command {cmd:#04x} from ID {can_id} in {timeout_s} s"
                )
            return self._queues[key].popleft()

    def pending(self, can_id: int, cmd: int) -> int:
        """Return how many frames with this ID and command code are unread."""
        with self._changed:
            self._raise_if_failed()
            return len(self._queues[(can_id, cmd)])

    def drain(self, can_id: int, cmd: int) -> list[frame.Frame]:
        """Take all unread frames with this ID and command code, oldest first."""
        with self._changed:
            self._raise_if_failed()
            frames = list(self._queues[(can_id, cmd)])
            self._queues[(can_id, cmd)].clear()
            return frames

    # ---------------- Internals ----------------

    def _raise_if_failed(self) -> None:
        if self._error is not None:
            raise BusError(f"reader stopped: {self._error}") from self._error

    def _write_log(self, direction: str, can_id: int, data: bytes) -> int:
        with self._log_lock:
            now_ns = time.monotonic_ns()
            self._log.write(f"{now_ns},{direction},{can_id:03X},{data.hex(' ')}\n")
            return now_ns

    def _run(self) -> None:
        """Thread body. A failure is stored and raised in the caller's thread."""
        try:
            while not self._stop.is_set():
                # The timeout only sets how quickly close() is noticed.
                message = self._can.recv(timeout=0.05)
                if message is not None:
                    self._handle(message)
        except BaseException as error:
            with self._changed:
                self._error = error
                self._changed.notify_all()

    def _handle(self, message: can.Message) -> None:
        data = bytes(message.data)
        self._write_log("RX", message.arbitration_id, data)
        if message.is_error_frame or message.is_extended_id or message.is_remote_frame:
            raise BusError(f"unexpected kind of CAN frame: {message}")
        try:
            parsed = frame.parse_frame(message.arbitration_id, data)
        except frame.ChecksumError:
            if not self._drop_bad_checksums:
                raise
            # Seen on the bench: once in about 270,000 frames, a reply was
            # followed by a second copy with one byte changed (FINDINGS.md).
            # The frame is already in the log.
            with self._changed:
                self.bad_checksum_count += 1
                self.last_bad_frame = f"ID {message.arbitration_id:#05x}, data {data.hex(' ')}"
            return
        with self._changed:
            self._queues[(parsed.can_id, parsed.cmd)].append(parsed)
            self._changed.notify_all()
