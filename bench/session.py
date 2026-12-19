"""Shared setup for bench scripts: logging, limits and the emergency stop.

    with bench_session("move_abs") as s:
        s.move_abs(speed=60, acc=10, target=s.start + 4096)

A session
* refuses to start while another known motor program is running,
* records three logs under traces/<name>_NN: the driver's frame log (.can.csv),
  an independent candump (.candump.log) and the external encoder (.encoder.csv),
* reads the start position, which the position window is measured from
  (+/-2 revolutions unless the script passes wider safety.Limits),
* sends emergency stop (0xF7) if the script fails or Ctrl+C is pressed.
"""

from __future__ import annotations

import contextlib
import os
import subprocess
import time
from pathlib import Path

from serial.tools import list_ports

from bench import safety
from bench.encoder_reader import COUNTS_PER_REV as EXT_COUNTS_PER_REV
from bench.encoder_reader import EncoderReader
from mks_driver import frame
from mks_driver import motor as mks
from mks_driver.bus import Bus
from mks_driver.units import COUNTS_PER_REV

CAN_ID = 1
ESP32_USB_ID = (0x1A86, 0x55D3)  # the ESP32 board's USB-to-UART bridge
OTHER_CONTROLLERS = ("rb_diag", "trajectory_server", "mks-servo-simulator", "move_group")
TRACES = Path("traces")  # relative on purpose: logs must not contain home paths


class Session:
    """What a bench script works with. Motion goes through the checked methods."""

    def __init__(
        self,
        motor: mks.Motor,
        encoder: EncoderReader,
        stem: Path,
        limits: safety.Limits = safety.BENCH,
    ):
        self.limits = limits
        self.motor = motor
        self.encoder = encoder
        self.stem = stem
        self.start = motor.read_encoder()

    # ---------------- Checked motion ----------------

    def move_abs(self, speed: int, acc: int, target: int, *, replace: bool = False) -> int:
        safety.check_speed_acc(speed, acc, self.limits)
        safety.check_target(self.start, target, self.limits)
        return self.motor.move_abs(speed, acc, target, replace=replace)

    def send_move_abs(self, speed: int, acc: int, target: int) -> int:
        """Send a checked 0xF5 move WITHOUT reading any reply. Return the TX time.

        For experiments on reply ordering, where the driver's own reply handling
        would get in the way. Read the replies from the frame log afterwards.
        """
        safety.check_speed_acc(speed, acc, self.limits)
        safety.check_target(self.start, target, self.limits)
        payload = frame.pack_uint(speed, 2) + bytes([acc]) + frame.pack_int24(target)
        return self.motor.bus.send(self.motor.can_id, mks.MOVE_ABS_AXIS, payload)

    def stop_move_abs(self, acc: int) -> int:
        safety.check_stop_acc(acc, self.limits)
        return self.motor.stop_move_abs(acc)

    def run_speed_timed(
        self,
        dir_bit: int,
        speed: int,
        acc: int,
        seconds: float,
        stop_acc: int | None,
        stop_timeout_s: float = 5.0,
        on_poll=None,
    ) -> tuple[list[tuple[int, int]], list[int]]:
        """Run in speed mode for a limited time, then stop.

        Args:
            stop_acc: ramp for the 0xF6 stop (0 = immediate). None ends the run
                with emergency stop (0xF7) instead.
            stop_timeout_s: how long to wait for the "stopped" reply (status 2)
                after a ramped stop. Ramping down from a high speed takes long.
            on_poll: called with no arguments once per watchdog poll while the
                motor runs, for scripts that take their own readings.

        While running, the motor's encoder is polled about every 10 ms. If it
        leaves the session's window, LimitError is raised, and the
        session's emergency stop follows.

        Returns (samples, stop_statuses): samples are (esp_us, external count)
        pairs taken while running; stop_statuses are the status bytes of the
        replies to the stop, in the order received.
        """
        safety.check_speed_acc(speed, acc, self.limits)
        safety.check_run_time(seconds, self.limits)
        if stop_acc is not None:
            safety.check_stop_acc(stop_acc, self.limits)
        self.motor.run_speed(dir_bit, speed, acc)
        samples = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            position = self.motor.read_encoder()
            if not safety.inside_window(self.start, position, self.limits):
                raise safety.LimitError(f"left the window at {position} counts")
            sample = self.encoder.latest()
            samples.append((sample.esp_us, sample.count))
            if on_poll is not None:
                on_poll()
            time.sleep(0.01)
        if stop_acc is None:
            self.motor.emergency_stop()
            return samples, []
        statuses = [self.motor.stop_speed(stop_acc)]
        if statuses[0] == mks.STATUS_STARTING:
            statuses.append(self.motor.wait_done(mks.SPEED_MODE, timeout_s=stop_timeout_s))
        return samples, statuses

    # ---------------- Measuring ----------------

    def positions(self) -> tuple[int, int]:
        """Return (motor encoder counts, external encoder counts), read together."""
        return self.motor.read_encoder(), self.encoder.latest().count

    def wait_still(self, timeout_s: float = 3.0) -> None:
        """Wait until the external encoder has not moved for 0.3 s."""
        end = time.monotonic() + timeout_s
        last, since = self.encoder.latest().count, time.monotonic()
        while time.monotonic() - since < 0.3:
            if time.monotonic() > end:
                raise TimeoutError("the shaft did not come to rest")
            time.sleep(0.02)
            now = self.encoder.latest().count
            if now != last:
                last, since = now, time.monotonic()

    def late_replies(self, cmd: int, seconds: float) -> list[int]:
        """Collect the status bytes of any further replies to `cmd` for a while."""
        time.sleep(seconds)
        return [f.payload[0] for f in self.motor.bus.drain(self.motor.can_id, cmd)]

    def return_to_start(self, speed: int = 60, acc: int = 10) -> None:
        """Move back to the start position and wait until the move is complete."""
        self.move_abs(speed, acc, self.start)
        self.motor.wait_done(mks.MOVE_ABS_AXIS, timeout_s=15.0)
        self.wait_still()


def emergency_stop_hard(motor: mks.Motor, times: int = 3, gap_s: float = 0.05) -> list[int]:
    """Send emergency stop (0xF7) several times and return the status of each.

    One 0xF7 is not enough after fast streaming: the motor can hold on to an
    old command and start it as soon as the current motion ends, even when an
    emergency stop ended it (FINDINGS.md, question 7). The repeats stop that
    motion within gap_s.

    Status 0 is not treated as an error here: the motor answers 0 to an
    emergency stop when it is already at rest.
    """
    statuses = []
    for _ in range(times):
        motor.bus.drain(motor.can_id, mks.EMERGENCY_STOP)
        motor.bus.send(motor.can_id, mks.EMERGENCY_STOP)
        statuses.append(motor.bus.wait_reply(motor.can_id, mks.EMERGENCY_STOP, motor.timeout_s).payload[0])
        time.sleep(gap_s)
    return statuses


def ext_to_motor_counts(ext_counts: int) -> float:
    """Convert external encoder counts (2400/rev) to motor counts (16384/rev)."""
    return ext_counts * COUNTS_PER_REV / EXT_COUNTS_PER_REV


def find_esp32_port() -> str:
    """Find the ESP32 by USB ID, because /dev/ttyACM numbers change on replugging."""
    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == ESP32_USB_ID]
    if len(ports) != 1:
        raise RuntimeError(f"expected one ESP32 encoder board, found {len(ports)}")
    return ports[0]


def _own_ancestors() -> set[str]:
    """Return the PIDs of this process and its parents, up to PID 1."""
    pids, pid = set(), str(os.getpid())
    while pid not in ("0", "1"):
        pids.add(pid)
        # Field 4 of /proc/<pid>/stat is the parent, after "pid (name) state".
        pid = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[1]
    return pids


def refuse_if_other_controller_runs() -> None:
    """Only one program may command the motor."""
    # The shell that started this script can mention these names in its own
    # command line (e.g. "grep rb_diag; python -m bench..."), so skip our parents.
    skip = _own_ancestors()
    for proc in Path("/proc").glob("[0-9]*/cmdline"):
        if proc.parent.name in skip:
            continue
        try:
            cmdline = proc.read_bytes().replace(b"\0", b" ").decode(errors="replace")
        except OSError:
            continue  # the process ended while we were looking
        for name in OTHER_CONTROLLERS:
            if name in cmdline:
                raise RuntimeError(
                    f"another motor program is running: {name} (pid {proc.parent.name})"
                )


def _free_stem(name: str) -> Path:
    """Return traces/<name>_NN for the first NN with no existing files."""
    for number in range(1, 100):
        stem = TRACES / f"{name}_{number:02d}"
        if not list(TRACES.glob(f"{stem.name}.*")):
            return stem
    raise RuntimeError(f"too many runs named {name}")


@contextlib.contextmanager
def bench_session(name: str, limits: safety.Limits = safety.BENCH):
    """Open the logs, motor and encoder for one bench run. See the module text.

    Args:
        limits: the limits the session's checked methods enforce. The default
            is the standard bench set.
    """
    refuse_if_other_controller_runs()
    stem = _free_stem(name)
    with contextlib.ExitStack() as stack:
        # Independent backup of the driver's own log, as raw as it gets.
        dump_file = stack.enter_context(open(f"{stem}.candump.log", "x"))
        candump = subprocess.Popen(["candump", "-L", "can0"], stdout=dump_file)
        stack.callback(candump.wait)
        stack.callback(candump.terminate)
        time.sleep(0.2)  # let candump open the interface before the first frame

        bus = stack.enter_context(Bus("can0", log_path=f"{stem}.can.csv"))
        motor = mks.Motor(bus, CAN_ID)
        encoder = stack.enter_context(
            EncoderReader(find_esp32_port(), csv_path=f"{stem}.encoder.csv")
        )
        session = Session(motor, encoder, stem, limits)
        print(f"logging to {stem}.*   start position {session.start} counts")
        if limits != safety.BENCH:
            print(f"NON-DEFAULT LIMITS: {limits}")
        try:
            yield session
        except BaseException as error:
            # Covers Ctrl+C too. The original error is re-raised either way.
            try:
                error.add_note(f"emergency stop (0xF7) sent 3 times, replies {emergency_stop_hard(motor)}")
            except BaseException as stop_error:
                error.add_note(f"EMERGENCY STOP FAILED: {stop_error!r}")
            raise
        finally:
            time.sleep(0.3)  # catch late frames and the last encoder samples
