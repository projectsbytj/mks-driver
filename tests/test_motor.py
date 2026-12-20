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
from mks_driver import motor as mks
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


# ---------------- Replacing a running move (recorded) ----------------


def load_can_csv(name):
    """Return [(tx data, [rx data until the next TX])] from a driver frame log."""
    exchanges = []
    for line in (TRACE.parent / name).read_text().splitlines()[1:]:
        _, direction, _, data = line.split(",")
        if direction == "TX":
            exchanges.append((bytes.fromhex(data), []))
        else:
            exchanges[-1][1].append(bytes.fromhex(data))
    return exchanges


def test_recorded_burst_of_replaced_moves(rig):
    """Replay the "burst" case of q2_retarget: six moves, one completion."""
    motor, fake, _ = rig
    exchanges = load_can_csv("q2_retarget_01.can.csv")
    start = next(i for i, (tx, _) in enumerate(exchanges) if tx.hex() == "f5003c0a0041900d") - 1
    burst = exchanges[start : start + 6]
    assert [len(rx) for _, rx in burst] == [1, 1, 1, 1, 1, 2]  # as recorded
    for tx, rx in burst:
        fake.replies[tx] = rx
        speed, acc = frame.unpack_uint(tx[1:3], 2), tx[3]
        assert motor.move_abs(speed, acc, frame.unpack_int24(tx[4:7]), replace=True) == 1
    assert motor.wait_done(0xF5, 0.2) == 2
    assert motor.bus.pending(1, 0xF5) == 0


def test_recorded_stop_during_a_move(rig):
    """Replay check_stop_move_01: move, stop with a ramp, one completion."""
    motor, fake, _ = rig
    exchanges = [e for e in load_can_csv("check_stop_move_01.can.csv") if e[0][0] == 0xF5]
    (move_tx, move_rx), (stop_tx, stop_rx) = exchanges[:2]
    fake.replies.update({move_tx: move_rx, stop_tx: stop_rx})
    assert motor.move_abs(60, 10, 16383) == 1
    assert motor.stop_move_abs(10) == 1
    assert motor.wait_done(0xF5, 0.2) == 2


def test_replace_takes_the_unread_completion_of_a_finished_move(rig):
    """As recorded in q2_zero_move: each move answers 1 then 2."""
    motor, fake, _ = rig
    request = frame.build_frame(1, 0xF5, bytes.fromhex("00 3C 0A 00 04 00"))
    fake.replies[request] = [reply(0xF5, 1), reply(0xF5, 2)]
    assert motor.move_abs(60, 10, 1024) == 1
    time.sleep(0.1)  # the completion is now unread
    with pytest.raises(MotorError, match="unread"):
        motor.move_abs(60, 10, 1024)
    assert motor.move_abs(60, 10, 1024, replace=True) == 1
    assert motor.wait_done(0xF5, 0.2) == 2


def test_synthetic_completion_crossing_the_new_command(rig):
    """Not seen on the motor: the old move's 2 arrives just ahead of the new 1."""
    motor, fake, _ = rig
    request = frame.build_frame(1, 0xF5, bytes.fromhex("00 3C 0A 00 04 00"))
    fake.replies[request] = [reply(0xF5, 2), reply(0xF5, 1), reply(0xF5, 2)]
    assert motor.move_abs(60, 10, 1024, replace=True) == 1
    assert motor.wait_done(0xF5, 0.2) == 2


def test_synthetic_failed_earlier_move_blocks_replace(rig):
    motor, fake, _ = rig
    fake.inject(reply(0xF5, 0))
    time.sleep(0.1)
    with pytest.raises(MotorError):
        motor.move_abs(60, 10, 1024, replace=True)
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


# ---------------- Phase 6: extra reads and stored settings ----------------


def test_recorded_speed_angle_error_and_protection(rig):
    motor, fake, _ = rig
    assert motor.read_speed() == 0
    assert motor.read_angle_error() == -3  # recorded reply: ff ff ff fd
    assert motor.read_protection() is False
    assert fake.sent == [bytes.fromhex("3233"), bytes.fromhex("393a"), bytes.fromhex("3e3f")]


def test_recorded_settings(rig):
    motor, fake, _ = rig
    assert motor.read_setting(mks.SET_WORK_MODE) == bytes([mks.MODE_SR_VFOC])
    assert motor.read_setting(mks.SET_WORKING_CURRENT) == (2000).to_bytes(2, "big")
    assert motor.read_setting(mks.SET_RESPOND) == b"\x01\x01"
    assert fake.sent[0] == bytes.fromhex("008283")


def test_synthetic_unreadable_setting_raises(rig):
    motor, fake, _ = rig
    fake.replies[reply(0x00, 0x80)] = [reply(0x80, 0xFF, 0xFF)]
    with pytest.raises(MotorError, match="cannot be read"):
        motor.read_setting(0x80)


def test_synthetic_negative_speed(rig):
    motor, fake, _ = rig
    fake.replies[reply(0x32)] = [reply(0x32, 0xFF, 0xC4)]
    assert motor.read_speed() == -60


def test_set_commands_build_the_manual_layouts(rig):
    """The frames follow manual section 5.2; the replies here are synthetic."""
    motor, fake, _ = rig
    fake.replies[reply(0x83, 0x07, 0xD0)] = [reply(0x83, 1)]
    fake.replies[reply(0x8C, 1, 0)] = [reply(0x8C, 1)]
    fake.replies[reply(0x82, 5)] = [reply(0x82, 1)]
    motor.set_working_current(2000)
    motor.set_respond(True, False)
    motor.set_work_mode(mks.MODE_SR_VFOC)
    assert fake.sent == [
        bytes.fromhex("8307d05b"), bytes.fromhex("8c01008e"), bytes.fromhex("820588")
    ]


def test_synthetic_failed_set_raises(rig):
    motor, fake, _ = rig
    fake.replies[reply(0x83, 0x03, 0xE8)] = [reply(0x83, 0)]
    with pytest.raises(MotorError):
        motor.set_working_current(1000)


@pytest.mark.parametrize("call", [
    lambda m: m.set_working_current(3001),
    lambda m: m.set_working_current(-1),
    lambda m: m.set_work_mode(6),
])
def test_out_of_range_settings_are_refused_before_sending(rig, call):
    motor, fake, _ = rig
    with pytest.raises(ValueError):
        call(motor)
    assert fake.sent == []


def test_recorded_release_with_nothing_tripped_raises(rig):
    """Reply 3d 00 3e, recorded in traces/check_extras_02.can.csv."""
    motor, fake, _ = rig
    fake.replies[reply(0x3D)] = [bytes.fromhex("3d003e")]
    with pytest.raises(MotorError):
        motor.release_protection()


def test_recorded_set_zero(rig):
    """Request 92 93 and reply 92 01 94, recorded in traces/check_set_zero_01.can.csv."""
    motor, fake, _ = rig
    fake.replies[bytes.fromhex("9293")] = [bytes.fromhex("920194")]
    motor.set_zero()
    assert fake.sent == [bytes.fromhex("9293")]


def test_recorded_emergency_stop_at_rest_raises(rig):
    """Reply f7 00 f8, recorded in traces/q15_estop_at_rest_01.can.csv."""
    motor, fake, _ = rig
    fake.replies[reply(0xF7)] = [reply(0xF7, 0)]
    with pytest.raises(MotorError):
        motor.emergency_stop()


def test_recorded_home_params(rig):
    """Request and reply recorded in traces/h0_home_settings_03.can.csv."""
    motor, fake, _ = rig
    fake.replies[bytes.fromhex("900101000a00009d")] = [bytes.fromhex("900192")]
    motor.set_home_params(trig_high=True, dir_ccw=True, speed=10, end_limit=False)
    assert fake.sent == [bytes.fromhex("900101000a00009d")]


def test_home_speed_out_of_range_is_refused(rig):
    motor, fake, _ = rig
    with pytest.raises(ValueError):
        motor.set_home_params(True, False, 3001, False)
    assert fake.sent == []


def test_recorded_go_home_start_then_done(rig):
    """Replies 91 01 93 then 91 02 94, recorded in traces/h2_home_02.can.csv."""
    motor, fake, _ = rig
    fake.replies[bytes.fromhex("9192")] = [bytes.fromhex("910193"), bytes.fromhex("910294")]
    assert motor.go_home() == 1
    assert motor.wait_done(mks.GO_HOME, timeout_s=1.0) == 2


def test_synthetic_go_home_failure_raises(rig):
    motor, fake, _ = rig
    fake.replies[reply(0x91)] = [reply(0x91, 0)]
    with pytest.raises(MotorError):
        motor.go_home()


def test_recorded_set_protection(rig):
    """Request 88 01 8a and reply 88 01 8a, recorded in traces/h0_home_settings_02.can.csv."""
    motor, fake, _ = rig
    fake.replies[bytes.fromhex("88018a")] = [bytes.fromhex("88018a")]
    motor.set_protection(True)
    assert fake.sent == [bytes.fromhex("88018a")]


def test_recorded_move_into_end_limit_ends_with_status_3(rig):
    """A move to -40 on the pressed switch with EndLimit on: f5 01 then f5 03.

    Recorded in traces/h4_end_limit_01.can.csv.
    """
    motor, fake, _ = rig
    request = bytes.fromhex("f5000a0affffd8e0")
    fake.replies[request] = [bytes.fromhex("f501f7"), bytes.fromhex("f503f9")]
    assert motor.move_abs(speed=10, acc=10, target=-40) == 1
    assert motor.wait_done(mks.MOVE_ABS_AXIS, timeout_s=1.0) == mks.STATUS_END_LIMIT


def test_synthetic_nolimit_home_params_frame(rig):
    """Layout per manual 5.4: return distance (4 bytes), current (2 bytes)."""
    motor, fake, _ = rig
    fake.replies[reply(0x94, 0, 0, 0x20, 0, 0x01, 0x90)] = [reply(0x94, 1)]
    motor.set_nolimit_home_params(0x2000, 400)
    assert fake.sent == [reply(0x94, 0, 0, 0x20, 0, 0x01, 0x90)]
