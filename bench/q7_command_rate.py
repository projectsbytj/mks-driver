"""Bench question 7: how fast can 0xF5 targets usefully be streamed?

Streams a smooth path, out one revolution and back in 4 s (peak 47 RPM), as a
series of 0xF5 commands at a fixed rate. Each command carries the path's speed
at that moment (plus 2, so the motor can catch up) and acc 100.

Two ways of sending:
    ack      wait for each command's status 1 before the next tick
    no-wait  send without reading replies; count them afterwards

For each rate it reports whether the rate was held, whether every command was
acknowledged, and how closely the external encoder followed the path.

    python -m bench.q7_command_rate
"""

import math
import sys
import time

from bench.analyze import load_can_log, load_encoder_log, percentile
from bench.session import bench_session, ext_to_motor_counts
from mks_driver import motor as mks
from mks_driver.units import COUNTS_PER_REV as REV
from mks_driver.units import counts_to_degrees

PERIOD_S = 4.0
ACC = 100
TRIALS = [("ack", hz) for hz in (10, 20, 50, 100, 200, 500)] + [("no-wait", 1000), ("no-wait", 2000)]


def path(t: float) -> tuple[float, float]:
    """Return (position in counts from the start, speed in RPM) at time t."""
    w = 2 * math.pi / PERIOD_S
    return REV / 2 * (1 - math.cos(w * t)), 60 * 0.5 * w * math.sin(w * t)


def stream(s, mode: str, hz: int) -> tuple[int, int, int]:
    """Stream one path. Return (first tick ns, end ns, ticks that started late)."""
    ticks = int(PERIOD_S * hz)
    late = 0
    begin = time.monotonic()
    begin_ns = time.monotonic_ns()
    for tick in range(ticks + 1):
        due = begin + tick / hz
        delay = due - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elif delay < -0.5 / hz:
            late += 1
        position, rpm = path(tick / hz)
        speed = max(3, round(abs(rpm)) + 2)
        target = s.start + round(position)
        if mode == "ack":
            s.move_abs(speed, ACC, target, replace=True)
        else:
            s.send_move_abs(speed, ACC, target)
    return begin_ns, time.monotonic_ns(), late


def main() -> int:
    marks = []
    with bench_session("q7_command_rate") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        for mode, hz in TRIALS:
            s.wait_still()
            _, ext0 = s.positions()
            begin_ns, end_ns, late = stream(s, mode, hz)
            # Finish cleanly: the last streamed commands have a very low speed.
            time.sleep(0.2)
            s.motor.bus.drain(s.motor.can_id, mks.MOVE_ABS_AXIS)
            s.return_to_start(speed=30, acc=ACC)
            marks.append((mode, hz, begin_ns, end_ns, late, ext0))
            time.sleep(0.3)
        stem = s.stem

    log = [f for f in load_can_log(stem) if f.data[0] == mks.MOVE_ABS_AXIS]
    rows = load_encoder_log(stem)
    print(f"{'mode':8}{'Hz':>5}{'sent':>6}{'ack 1':>6}{'late':>5}{'ack ms p50/max':>16}"
          f"{'error deg rms/max':>19}{'lag ms':>8}")
    for mode, hz, begin_ns, end_ns, late, ext0 in marks:
        window = [f for f in log if begin_ns <= f.ns <= end_ns + 100e6]
        sent = [f for f in window if f.tx]
        acks = [f for f in window if not f.tx and f.data[1] == 1]
        # Latency: each ack against the latest TX before it.
        ms, last_tx = [], None
        for f in window:
            if f.tx:
                last_tx = f.ns
            elif f.data[1] == 1 and last_tx is not None:
                ms.append((f.ns - last_tx) / 1e6)
        # Tracking: external encoder (which counts the other way) against the path.
        errors, best = [], None
        samples = [r for r in rows if begin_ns <= r[0] <= end_ns]
        actual = [(r[0], -ext_to_motor_counts(r[2] - ext0)) for r in samples]
        for lag_ms in range(0, 400, 5):  # find the delay that explains most of the error
            e = [counts_to_degrees(a - path(max(0.0, (ns - begin_ns) / 1e9 - lag_ms / 1e3))[0]) for ns, a in actual]
            rms = math.sqrt(sum(x * x for x in e) / len(e))
            if best is None or rms < best[0]:
                best = (rms, lag_ms)
        errors = [counts_to_degrees(a - path((ns - begin_ns) / 1e9)[0]) for ns, a in actual]
        rms = math.sqrt(sum(x * x for x in errors) / len(errors))
        print(f"{mode:8}{hz:5d}{len(sent):6d}{len(acks):6d}{late:5d}"
              f"{percentile(ms, 0.5):9.2f}/{max(ms):5.2f}"
              f"{rms:11.2f}/{max(abs(x) for x in errors):6.2f}"
              f"{best[1]:6d} ({best[0]:.2f})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
