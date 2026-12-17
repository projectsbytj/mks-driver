"""Read the external bench encoder (ESP32-S3) in a background thread.

The ESP32 (firmware/encoder_esp32s3) sends one line per sample at 500 Hz:

    <timestamp_us>,<count>      2400 counts per revolution
    # <text>                    status message, never a sample

Two clocks appear in every sample, for different jobs:

* host_ns is time.monotonic_ns() on this laptop when the sample arrived. The
  CAN frame log uses the same clock, so this is what lines encoder data up with
  CAN events. It includes USB delay, and samples that arrive in one USB packet
  get nearly the same value.
* esp_us is the ESP32's own clock when the count was read. Its spacing is exact,
  so use it for speed and acceleration.

Failures are loud. If the port disappears, a line is corrupt or the ESP32
reboots (which loses the count), the reader thread stops and every later call
raises EncoderError. It never reconnects by itself.

Run it directly to check the rig:

    python -m bench.encoder_reader --port /dev/ttyACM0 --seconds 5 --zero
"""

from __future__ import annotations

import argparse
import re
import sys
import threading
import time
from pathlib import Path
from typing import NamedTuple, TextIO

import serial

BAUD = 921600  # must match SERIAL_BAUD in the firmware
SAMPLE_PERIOD_US = 2000  # must match SAMPLE_RATE_HZ (500 Hz) in the firmware
COUNTS_PER_REV = 2400  # 600 pulses/rev x 4 edges
BOOT_BANNER = "ready"  # the firmware prints "encoder_esp32s3 v1.0 ready" at boot

# Opening the port can reset the ESP32 through the DTR/RTS lines. Its boot ROM
# then prints text at another baud rate, which arrives as garbage. Wait this long
# for a possible reboot to finish before talking to the firmware.
SETTLE_S = 1.5

# Reply that each command produces, used to confirm that it was carried out.
_ACKS = {
    "z": "zeroed",
    "s": "stream stopped",
    "g": "stream started",
    "i": "encoder_esp32s3",
}

_SAMPLE_RE = re.compile(rb"(\d+),(-?\d+)")


class EncoderError(RuntimeError):
    """The encoder stream failed, or did not answer in time."""


class Sample(NamedTuple):
    host_ns: int  # laptop clock at arrival, time.monotonic_ns()
    esp_us: int  # ESP32 clock when the count was read, microseconds since boot
    count: int  # quadrature count, 2400 per revolution


def parse_line(line: bytes, host_ns: int) -> Sample | str:
    """Decode one line: a Sample, or the text of a '#' status message.

    Raises EncoderError for anything else. Strict on purpose: a half-received
    line such as "123,45" instead of "123,4567" must not become a position.
    """
    line = line.strip()
    if line.startswith(b"#"):
        return line[1:].decode("ascii", errors="replace").strip()
    match = _SAMPLE_RE.fullmatch(line)
    if match is None:
        raise EncoderError(f"corrupt line from the encoder: {line!r}")
    return Sample(host_ns, int(match[1]), int(match[2]))


class EncoderReader:
    """Background reader for the encoder stream.

        with EncoderReader("/dev/ttyACM0", csv_path="traces/run.csv") as encoder:
            encoder.zero()
            ...
            print(encoder.latest().count)

    Args:
        port: serial device. There is no default, because the CANable can also
            appear as /dev/ttyACM*, and guessing could open the wrong device.
        csv_path: if given, log every sample there. An existing file is never
            overwritten, so a recorded trace cannot be lost by accident.
        settle_s: how long to wait after opening the port (see SETTLE_S).
    """

    def __init__(
        self,
        port: str,
        csv_path: str | Path | None = None,
        settle_s: float = SETTLE_S,
    ):
        self._settle_s = settle_s
        self._csv: TextIO | None = None
        # Guards everything below, and wakes callers when something arrives.
        self._changed = threading.Condition()
        self._latest: Sample | None = None
        self._statuses: list[str] = []
        self._error: BaseException | None = None
        self._samples = 0
        self._missed = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._run, name="encoder-reader", daemon=True
        )
        # exclusive: a second program on this port would steal part of the data.
        self._serial = serial.Serial(port, BAUD, timeout=0.1, exclusive=True)
        try:
            if csv_path is not None:
                self._csv = open(csv_path, "x", encoding="ascii")
                self._csv.write("host_ns,esp_us,count\n")
        except BaseException:
            self._serial.close()
            raise

    # ---------------- Life cycle ----------------

    def __enter__(self) -> EncoderReader:
        self.start()
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()

    def start(self) -> None:
        """Start reading, and return once the stream is confirmed to be running."""
        self._thread.start()
        try:
            time.sleep(self._settle_s)
            # Doubles as a handshake (see _read_loop), and restarts a stream that
            # was stopped with 's' in an earlier session.
            self.resume()
            self._wait(lambda: self._latest is not None, 1.0, "the first sample")
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        """Stop the thread, then close the port and the CSV file."""
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
            if self._thread.is_alive():
                # Closing the files under a running thread would hide the problem.
                raise EncoderError("the reader thread did not stop")
        self._serial.close()
        if self._csv is not None:
            self._csv.close()

    # ---------------- Data ----------------

    def latest(self, max_age_s: float = 0.1) -> Sample:
        """Return the newest sample.

        Raises EncoderError if there is none, or if it is older than max_age_s.
        An old position that looks current is worse than an error when it is
        used to decide whether the motor is still inside its safe window.
        """
        with self._changed:
            self._raise_if_failed()
            sample = self._latest
        if sample is None:
            raise EncoderError("no sample received yet")
        age_s = (time.monotonic_ns() - sample.host_ns) / 1e9
        if age_s > max_age_s:
            raise EncoderError(f"the newest sample is {age_s:.3f} s old")
        return sample

    def stats(self) -> tuple[int, int]:
        """Return (samples received, samples missed) since the start.

        Missed samples are found from gaps in the ESP32 timestamps, so this
        catches lines lost anywhere between the ESP32 and this thread. The count
        itself stays correct, because the ESP32 counts in hardware.
        """
        with self._changed:
            self._raise_if_failed()
            return self._samples, self._missed

    # ---------------- Commands ----------------

    def zero(self) -> None:
        """Zero the count. latest() then only returns samples taken after it."""
        self._command("z")
        self._wait(lambda: self._latest is not None, 1.0, "a sample after zeroing")

    def pause(self) -> None:
        """Stop the sample stream. latest() raises until resume() is called."""
        self._command("s")

    def resume(self) -> None:
        """Restart the sample stream."""
        self._command("g")

    def info(self) -> str:
        """Return the firmware's diagnostics line (dropped, resyncs, count...)."""
        return self._command("i")

    def _command(self, letter: str) -> str:
        """Send a one-letter command and return the status line that confirms it."""
        expected = _ACKS[letter]
        with self._changed:
            self._raise_if_failed()
            self._statuses.clear()  # an older reply must not confirm this command
        self._serial.write(letter.encode("ascii") + b"\n")

        def find_reply() -> str | None:
            return next((s for s in self._statuses if s.startswith(expected)), None)

        return self._wait(find_reply, 1.0, f"the reply to {letter!r}")

    # ---------------- Internals ----------------

    def _wait(self, condition, timeout_s: float, what: str):
        """Wait until condition() is true and return its value, or raise."""
        with self._changed:
            result = self._changed.wait_for(
                lambda: self._error or condition(), timeout_s
            )
            self._raise_if_failed()
            if not result:
                raise EncoderError(f"timed out waiting for {what}")
            return result

    def _raise_if_failed(self) -> None:
        if self._error is not None:
            raise EncoderError(f"reader stopped: {self._error}") from self._error

    def _run(self) -> None:
        """Thread body. Any failure is stored, then raised in the caller's thread."""
        try:
            self._read_loop()
        except BaseException as error:
            with self._changed:
                self._error = error
                self._changed.notify_all()

    def _read_loop(self) -> None:
        buffer = b""
        # Until the reply to the 'g' sent by start() arrives, the input can be boot
        # noise or half a line, so it is discarded. After that reply the stream is
        # known to be clean, and anything unreadable is an error.
        synced = False
        while not self._stop.is_set():
            # Block for one byte, then take whatever else has already arrived.
            chunk = self._serial.read(1)
            chunk += self._serial.read(self._serial.in_waiting)
            host_ns = time.monotonic_ns()
            if not chunk:
                continue
            *lines, buffer = (buffer + chunk).split(b"\n")
            for line in lines:
                synced = synced or line.strip() == b"# " + _ACKS["g"].encode()
                if synced:
                    self._handle(parse_line(line, host_ns))

    def _handle(self, item: Sample | str) -> None:
        with self._changed:
            if isinstance(item, str):
                if item.endswith(BOOT_BANNER):
                    raise EncoderError("the ESP32 rebooted; its count was lost")
                if item == _ACKS["z"]:
                    self._latest = None  # taken before the zero: no longer valid
                elif item == _ACKS["g"]:
                    self._latest = None  # the pause is not a run of missed samples
                self._statuses.append(item)
                # Bounded: nobody reads status lines that arrive unasked.
                del self._statuses[:-50]
            else:
                if self._latest is not None:
                    gap_us = item.esp_us - self._latest.esp_us
                    if gap_us <= 0:
                        raise EncoderError("ESP32 time went backwards (reboot?)")
                    # Rounded, because single samples jitter by some microseconds.
                    self._missed += max(0, round(gap_us / SAMPLE_PERIOD_US) - 1)
                self._latest = item
                self._samples += 1
                if self._csv is not None:
                    self._csv.write(f"{item.host_ns},{item.esp_us},{item.count}\n")
            self._changed.notify_all()


def main() -> int:
    """Print the live count, then a pass/fail summary of the stream's health."""
    parser = argparse.ArgumentParser(description="Check the ESP32 encoder stream.")
    parser.add_argument("--port", required=True, help="e.g. /dev/ttyACM0")
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--csv", help="log samples to this new file")
    parser.add_argument("--zero", action="store_true", help="zero the count first")
    args = parser.parse_args()

    with EncoderReader(args.port, csv_path=args.csv) as encoder:
        if args.zero:
            encoder.zero()
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            count = encoder.latest().count
            print(f"\rcount {count:+8d}   {count / COUNTS_PER_REV:+9.4f} rev", end="")
            time.sleep(0.05)
        samples, missed = encoder.stats()
        print(f"\n{encoder.info()}\nsamples={samples} missed={missed}")
    print("PASS" if missed == 0 else "FAIL: samples were lost on the way")
    return 0 if missed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
