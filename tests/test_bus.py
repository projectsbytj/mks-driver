"""A received frame with a wrong checksum: stop (default) or drop and count.

The bad frame is the one recorded from the bench in
traces/ros_bad_checksum_01.can.csv: a second copy of an encoder reply, with
one payload byte changed from ff to f8, that arrived right after the real one.
"""

import queue
import time

import can
import pytest

from mks_driver import frame
from mks_driver.bus import Bus, BusError, ReplyTimeout

BAD = bytes.fromhex("31 ff f8 ff ff f2 85 a5")
GOOD = bytes.fromhex("31 ff ff ff ff f2 85 a5")


class FakeCan:
    def __init__(self):
        self._rx = queue.Queue()

    def send(self, message):
        pass

    def inject(self, data):
        self._rx.put(can.Message(arbitration_id=1, data=data, is_extended_id=False))

    def recv(self, timeout=None):
        try:
            return self._rx.get(timeout=timeout)
        except queue.Empty:
            return None

    def shutdown(self):
        pass


def test_the_recorded_frame_really_has_a_wrong_checksum():
    with pytest.raises(frame.ChecksumError):
        frame.parse_frame(1, BAD)
    assert frame.unpack_int48(frame.parse_frame(1, GOOD).payload) == -3451


def test_by_default_a_bad_checksum_stops_the_reader(tmp_path):
    fake = FakeCan()
    with Bus(log_path=tmp_path / "can.csv", can_bus=fake) as bus:
        fake.inject(BAD)
        time.sleep(0.2)
        with pytest.raises(BusError, match="checksum"):
            bus.wait_reply(1, 0x31, 0.05)
        with pytest.raises(BusError):
            bus.send(1, 0x31)
        assert bus.bad_checksum_count == 0


def test_when_asked_a_bad_checksum_is_logged_counted_and_dropped(tmp_path):
    fake = FakeCan()
    log = tmp_path / "can.csv"
    with Bus(log_path=log, can_bus=fake, drop_bad_checksums=True) as bus:
        fake.inject(BAD)
        with pytest.raises(ReplyTimeout):  # the reply is gone, and the caller is told
            bus.wait_reply(1, 0x31, 0.2)
        assert bus.bad_checksum_count == 1
        assert bus.last_bad_frame == "ID 0x001, data 31 ff f8 ff ff f2 85 a5"
        # The reader is still running: the next good frame arrives as usual.
        bus.send(1, 0x31)
        fake.inject(GOOD)
        assert bus.wait_reply(1, 0x31, 0.2).payload == GOOD[1:-1]
        assert bus.bad_checksum_count == 1
    assert "RX,001,31 ff f8 ff ff f2 85 a5" in log.read_text()


def test_other_impossible_frames_still_stop_the_reader(tmp_path):
    fake = FakeCan()
    with Bus(log_path=tmp_path / "can.csv", can_bus=fake, drop_bad_checksums=True) as bus:
        fake._rx.put(can.Message(arbitration_id=1, data=GOOD, is_extended_id=True))
        time.sleep(0.2)
        with pytest.raises(BusError, match="unexpected kind"):
            bus.wait_reply(1, 0x31, 0.05)
