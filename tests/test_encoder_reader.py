"""Test bench/encoder_reader.py against a fake ESP32 on a pseudo-terminal.

The fake only imitates the serial protocol. It says nothing about the real rig,
which is checked by hand in Phase 1.
"""

import os
import threading
import time
import tty

import pytest

from bench.encoder_reader import EncoderError, EncoderReader, Sample, parse_line


class FakeEsp32:
    """Streams samples and answers z/s/g/i like the firmware does."""

    def __init__(self):
        self.master, self._slave = os.openpty()
        tty.setraw(self._slave)  # no echo or newline translation
        self.port = os.ttyname(self._slave)
        self.count = 100
        self.esp_us = 1_000_000
        self.streaming = True
        self.inject = []  # raw bytes to send between two samples
        self.skip = 0  # number of samples to lose
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        os.set_blocking(self.master, False)
        # Start mid-line, as when connecting to a board that already streams.
        out = b"\xff\xfe9,12\n"
        while not self._stop.is_set():
            try:
                for letter in os.read(self.master, 100).decode():
                    out += self._reply(letter)
            except BlockingIOError:
                pass
            while self.inject:
                out += self.inject.pop(0)
            self.esp_us += 2000 * (1 + self.skip)
            self.skip = 0
            if self.streaming:
                out += b"%d,%d\n" % (self.esp_us, self.count)
            try:
                os.write(self.master, out)
            except BlockingIOError:
                pass
            out = b""
            time.sleep(0.002)

    def _reply(self, letter):
        if letter == "z":
            self.count = 0
            return b"# zeroed\r\n"
        if letter == "s":
            self.streaming = False
            return b"# stream stopped\r\n"
        if letter == "g":
            self.streaming = True
            return b"# stream started\r\n"
        if letter == "i":
            return b"# encoder_esp32s3 v1.0 dropped=0 resyncs=0\r\n"
        return b""

    def close(self):
        self._stop.set()
        self._thread.join()
        os.close(self.master)
        os.close(self._slave)


@pytest.fixture
def esp():
    fake = FakeEsp32()
    yield fake
    fake.close()


def wait_for_error(encoder):
    """Return the error that latest() raises within one second."""
    end = time.monotonic() + 1
    while time.monotonic() < end:
        try:
            encoder.latest(max_age_s=10)
        except EncoderError as error:
            return str(error)
        time.sleep(0.005)
    pytest.fail("the reader did not report an error")


def test_parse_line():
    assert parse_line(b"123456,-2400\r", 7) == Sample(7, 123456, -2400)
    assert parse_line(b"# zeroed\r", 7) == "zeroed"


@pytest.mark.parametrize("line", [b"", b"123", b"123,", b"1,2,3", b"\xff1,2", b"1, 2"])
def test_parse_line_rejects_garbage(line):
    with pytest.raises(EncoderError):
        parse_line(line, 0)


def test_stream_zero_and_info(esp):
    with EncoderReader(esp.port, settle_s=0.05) as encoder:
        assert encoder.latest().count == 100
        encoder.zero()
        assert encoder.latest().count == 0
        assert "dropped=0" in encoder.info()


def test_host_clock_is_monotonic_ns(esp):
    before = time.monotonic_ns()
    with EncoderReader(esp.port, settle_s=0.05) as encoder:
        assert before < encoder.latest().host_ns <= time.monotonic_ns()


def test_stream_left_stopped_is_resumed_at_start(esp):
    esp.streaming = False
    with EncoderReader(esp.port, settle_s=0.05) as encoder:
        assert encoder.latest().count == 100


def test_old_sample_raises_while_paused(esp):
    with EncoderReader(esp.port, settle_s=0.05) as encoder:
        encoder.pause()
        time.sleep(0.15)
        with pytest.raises(EncoderError, match="old"):
            encoder.latest()
        encoder.resume()
        encoder._wait(lambda: encoder._latest is not None, 1, "sample")
        encoder.latest()
        assert encoder.stats()[1] == 0  # the pause is not counted as missed


def test_missed_samples_are_counted(esp):
    with EncoderReader(esp.port, settle_s=0.05) as encoder:
        esp.skip = 3
        time.sleep(0.1)
        assert encoder.stats()[1] == 3


@pytest.mark.parametrize(
    "injected, message",
    [
        (b"# encoder_esp32s3 v1.0 ready\r\n", "rebooted"),
        (b"12#4,5\n", "corrupt"),
        (b"5,0\n", "backwards"),
    ],
)
def test_stream_faults_are_loud(esp, injected, message):
    with EncoderReader(esp.port, settle_s=0.05) as encoder:
        esp.inject.append(injected)
        assert message in wait_for_error(encoder)


def test_csv_log(esp, tmp_path):
    path = tmp_path / "run.csv"
    with EncoderReader(esp.port, csv_path=path, settle_s=0.05) as encoder:
        time.sleep(0.1)
        samples, _ = encoder.stats()
    header, *rows = path.read_text().splitlines()
    assert header == "host_ns,esp_us,count"
    assert len(rows) >= samples > 10
    assert all(len(row.split(",")) == 3 for row in rows)


def test_csv_never_overwrites(esp, tmp_path):
    path = tmp_path / "run.csv"
    path.write_text("precious")
    with pytest.raises(FileExistsError):
        EncoderReader(esp.port, csv_path=path)
    assert path.read_text() == "precious"


def test_silent_port_raises(esp):
    esp._reply = lambda letter: b""  # connected, but nothing answers
    with pytest.raises(EncoderError, match="timed out"):
        with EncoderReader(esp.port, settle_s=0.05):
            pass
