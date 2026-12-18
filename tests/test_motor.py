"""Test bus.py and motor.py without hardware.

Where possible the replies come from a recording of the real motor
(traces/phase2_read_only_check.log). Tests named "synthetic" use made-up replies,
for behaviour the motor has not been recorded doing yet.
"""

import queue
import time
from pathlib import Path

import can
import pytest

from mks_driver import frame, units
from mks_driver.bus import Bus, BusError, ReplyTimeout
from mks_driver.motor import Motor, MotorError

TRACE = Path(__file__).parent.parent / "traces" / "phase2_read_only_check.log"


def load_trace(path):
    """Return {request data: [reply data, ...]} from a "<ns> TX|RX id#hex" log."""
    replies, last = {}, None
    for line in path.read_text().splitlines():
        parts = line.split(maxsplit=2)
        if len(parts) != 3 or parts[1] not in ("TX", "RX"):
            continue
        data = bytes.fromhex(parts[2].split("#")[1])
        if parts[1] == "TX":
            last = replies.setdefault(data, [])
        else:
            last.append(data)
    return replies


class FakeCan:
    """Stands in for python-can: answers each request from a table."""

    def __init__(self, replies):
        self.replies = replies
        self.sent = []
        self._rx = queue.Queue()

    def send(self, message):
        self.sent.append(bytes(message.data))
        for data in self.replies.get(bytes(message.data), []):
            self.inject(data)

    def inject(self, data, can_id=1, **flags):
        self._rx.put(can.Message(arbitration_id=can_id, data=data, is_extended_id=False, **flags))

    def recv(self, timeout=None):
        try:
            return self._rx.get(timeout=timeout)
        except queue.Empty:
            return None

    def shutdown(self):
        pass


@pytest.fixture
def rig(tmp_path):
    fake = FakeCan(load_trace(TRACE))
    with Bus(log_path=tmp_path / "can.csv", can_bus=fake) as bus:
        yield Motor(bus, 1, timeout_s=0.2), fake, tmp_path / "can.csv"


def reply(cmd, *payload):
    return frame.build_frame(1, cmd, bytes(payload))


# ---------------- Replayed from the real motor ----------------


def test_recorded_reads(rig):
    motor, fake, _ = rig
    assert motor.read_encoder() == 1
    assert motor.query_status() == 1  # stopped
    assert motor.read_io() == 0x01  # IN_1 high: limit switch released
    assert fake.sent == [b"\x31\x32", b"\xf1\xf2", b"\x34\x35"]


def test_recorded_raw_reply_is_returned_untouched(rig):
    motor, _, _ = rig
    # 0x3B answers with two bytes on the real motor; the manual shows one.
    assert motor.send_raw(0x3B).payload == b"\x02\x02"


def test_every_frame_is_logged_with_the_monotonic_clock(rig):
    motor, _, log = rig
    before = time.monotonic_ns()
    motor.read_encoder()
    motor.bus.close()
    header, tx, rx = log.read_text().splitlines()
    assert header == "mono_ns,dir,can_id,data"
    assert tx.split(",")[1:] == ["TX", "001", "31 32"]
    assert rx.split(",")[1:] == ["RX", "001", "31 00 00 00 00 00 01 33"]
    assert before < int(tx.split(",")[0]) <= int(rx.split(",")[0]) <= time.monotonic_ns()


# ---------------- Frames the driver builds ----------------


def test_move_abs_builds_the_manual_example(rig):
    motor, fake, _ = rig
    fake.replies[bytes.fromhex("F5 02 58 02 00 40 00 92")] = [reply(0xF5, 1)]
    assert motor.move_abs(speed=600, acc=2, target=0x4000) == 1
    fake.replies[bytes.fromhex("F5 02 58 02 FF C0 00 11")] = [reply(0xF5, 1)]
    assert motor.move_abs(speed=600, acc=2, target=-0x4000) == 1


def test_stop_forms_build_the_manual_examples(rig):
    motor, fake, _ = rig
    fake.replies[bytes.fromhex("F5 00 00 04 00 00 00 FA")] = [reply(0xF5, 1)]
    fake.replies[bytes.fromhex("F6 00 00 02 F9")] = [reply(0xF6, 1)]
    assert motor.stop_move_abs(acc=4) == 1
    assert motor.stop_speed(acc=2) == 1


def test_run_speed_builds_the_manual_examples(rig):
    motor, fake, _ = rig
    fake.replies[bytes.fromhex("F6 01 40 02 3A")] = [reply(0xF6, 1)]
    fake.replies[bytes.fromhex("F6 81 40 02 BA")] = [reply(0xF6, 1)]
    assert motor.run_speed(dir_bit=0, speed=320, acc=2) == 1
    assert motor.run_speed(dir_bit=1, speed=320, acc=2) == 1


def test_enable_and_emergency_stop_frames(rig):
    motor, fake, _ = rig
    fake.replies[b"\xf3\x01\xf5"] = [reply(0xF3, 1)]
    fake.replies[b"\xf3\x00\xf4"] = [reply(0xF3, 1)]
    fake.replies[b"\xf7\xf8"] = [reply(0xF7, 1)]
    motor.enable(True)
    motor.enable(False)
    motor.emergency_stop()
    assert fake.sent == [b"\xf3\x01\xf5", b"\xf3\x00\xf4", b"\xf7\xf8"]


@pytest.mark.parametrize("speed, acc", [(3001, 1), (-1, 1), (100, 256), (100, -1)])
def test_out_of_range_values_are_refused_before_sending(rig, speed, acc):
    motor, fake, _ = rig
    with pytest.raises(ValueError):
        motor.move_abs(speed, acc, 0)
    with pytest.raises(ValueError):
        motor.run_speed(0, speed, acc)
    assert fake.sent == []


def test_target_must_fit_24_bits(rig):
    motor, fake, _ = rig
    with pytest.raises(OverflowError):
        motor.move_abs(100, 10, 1 << 23)
    assert fake.sent == []


# ---------------- Loud errors (synthetic replies) ----------------


def test_synthetic_status_zero_raises(rig):
    motor, fake, _ = rig
    fake.replies[frame.build_frame(1, 0xF5, bytes.fromhex("00 64 0A 00 00 00"))] = [reply(0xF5, 0)]
    fake.replies[b"\xf3\x01\xf5"] = [reply(0xF3, 0)]
    with pytest.raises(MotorError):
        motor.move_abs(100, 10, 0)
    with pytest.raises(MotorError):
        motor.enable(True)


def test_synthetic_two_stage_move(rig):
    motor, fake, _ = rig
    request = frame.build_frame(1, 0xF5, bytes.fromhex("00 64 0A 00 00 00"))
    fake.replies[request] = [reply(0xF5, 1), reply(0xF5, 2)]
    assert motor.move_abs(100, 10, 0) == 1
    assert motor.wait_done(0xF5, 0.2) == 2


def test_synthetic_failed_completion_raises(rig):
    motor, fake, _ = rig
    request = frame.build_frame(1, 0xF5, bytes.fromhex("00 64 0A 00 00 00"))
    fake.replies[request] = [reply(0xF5, 1), reply(0xF5, 0)]
    motor.move_abs(100, 10, 0)
    with pytest.raises(MotorError):
        motor.wait_done(0xF5, 0.2)


def test_no_reply_raises_timeout(rig):
    motor, fake, _ = rig
    fake.replies.clear()
    with pytest.raises(ReplyTimeout):
        motor.read_encoder()
    with pytest.raises(ReplyTimeout):
        motor.wait_done(0xF5, 0.05)


def test_unread_reply_blocks_the_next_request(rig):
    motor, fake, _ = rig
    fake.inject(reply(0x31, 0, 0, 0, 0, 0x12, 0x34))  # e.g. a late answer
    time.sleep(0.1)
    with pytest.raises(MotorError, match="unread"):
        motor.read_encoder()
    assert fake.sent == []
    assert len(motor.bus.drain(1, 0x31)) == 1
    assert motor.read_encoder() == 1


def test_emergency_stop_is_sent_despite_an_unread_reply(rig):
    motor, fake, _ = rig
    fake.replies[b"\xf7\xf8"] = [reply(0xF7, 1)]
    fake.inject(reply(0xF7, 1))
    time.sleep(0.1)
    motor.emergency_stop()
    assert fake.sent == [b"\xf7\xf8"]


def test_wrong_reply_length_raises(rig):
    motor, fake, _ = rig
    fake.replies[b"\x34\x35"] = [reply(0x34, 1, 1)]
    with pytest.raises(MotorError):
        motor.read_io()
    fake.replies[b"\x31\x32"] = [reply(0x31, 1, 2)]
    with pytest.raises(frame.FrameError):
        motor.read_encoder()


@pytest.mark.parametrize(
    "data, flags",
    [(b"\x31\x00\x99", {}), (b"\x31\x32", {"is_error_frame": True})],
    ids=["bad checksum", "error frame"],
)
def test_bad_frames_stop_the_bus_loudly(rig, data, flags):
    motor, fake, log = rig
    fake.inject(data, **flags)
    time.sleep(0.1)
    with pytest.raises(BusError):
        motor.read_encoder()
    motor.bus.close()
    assert "RX" in log.read_text()  # still logged before it was rejected


def test_log_is_never_overwritten(tmp_path):
    (tmp_path / "can.csv").write_text("precious")
    with pytest.raises(FileExistsError):
        Bus(log_path=tmp_path / "can.csv", can_bus=FakeCan({}))


def test_units():
    assert units.counts_to_degrees(16384) == 360.0
    assert units.degrees_to_counts(90) == 4096
    assert units.rad_per_s_to_rpm(units.rpm_to_rad_per_s(300)) == pytest.approx(300)
