"""Bench question 4, continued: real speed from 200 up to the motor's maximum.

The first speed test (q45_speed_ramps) stopped at 150 RPM, because faster runs
do not fit inside the standard +/-2 revolution window. This script runs with
wider limits, passed explicitly to the session:

* speed up to 3000 (the largest value the protocol carries),
* no fixed turn limit. Each run is still bounded: it has a time limit, and the
  watchdog stops the session if the motor ends up further from the start than
  the longest planned run plus a margin.
* acc stays at the bench value of 100, the steepest ramp used so far.

Each speed is run once in each direction, so the motor ends near where it
began. The speeds go up in steps, and the script stops going up as soon as the
motor fails to hold a speed within TOLERANCE, or the two encoders disagree
about the distance covered.

The manual warns against an immediate stop above 1000 RPM (section 6.3). So if
anything goes wrong during a run, a ramped stop is sent first and the shaft is
given time to come to rest, and only then does the session send its emergency
stop.

    python -m bench.q4b_high_speed
"""

import sys
import time

from bench import safety
from bench.encoder_reader import COUNTS_PER_REV as EXT_REV
from bench.session import bench_session, ext_to_motor_counts
from mks_driver import motor as mks
from mks_driver.units import COUNTS_PER_REV as REV

SPEEDS = [200, 300, 400, 600, 800, 1000, 1500, 2000, 2500, 3000]
ACC = 100
HOLD_S = 1.0
TOLERANCE = 0.03  # stop going faster if the held speed is more than 3% off
MAX_ENCODER_GAP_REV = 0.05  # stop if the encoders disagree by more per run


def manual_slope(acc: int) -> float:
    """RPM per second from section 6.1: one RPM every (256 - acc) x 50 us."""
    return 1.0 / ((256 - acc) * 50e-6)


def plan(speed: int) -> tuple[float, float]:
    """Return (ramp time in s, predicted travel in rev incl. ramp down)."""
    ramp_s = speed / manual_slope(ACC)
    return ramp_s, speed / 60 * (ramp_s + HOLD_S)


def fit_slope(points: list[tuple[float, float]]) -> float:
    """Least-squares slope of y over x."""
    n = len(points)
    mean_x = sum(x for x, _ in points) / n
    mean_y = sum(y for _, y in points) / n
    return sum((x - mean_x) * (y - mean_y) for x, y in points) / sum(
        (x - mean_x) ** 2 for x, _ in points
    )


def held_speed(samples: list[tuple[int, int]]) -> float:
    """|RPM| over the last 0.6 s of the run, from the external encoder.

    samples are (esp_us, count) pairs. The time base is the ESP32's own clock,
    so USB delays on the host do not affect the result.
    """
    unique = sorted(set(samples))
    last_us = unique[-1][0]
    tail = [(us / 60e6, count / EXT_REV) for us, count in unique if us >= last_us - 600_000]
    return abs(fit_slope(tail))


def ramped_abort(s, speed: int) -> None:
    """Bring the motor to rest with a ramp, for use when a run has failed."""
    try:
        s.motor.bus.drain(s.motor.can_id, mks.SPEED_MODE)
        s.motor.bus.send(s.motor.can_id, mks.SPEED_MODE, bytes([0, 0, ACC]))
        s.wait_still(timeout_s=speed / manual_slope(ACC) + 10)
    except BaseException as error:  # the caller's error matters more; report this one
        print(f"ramped abort failed: {error!r}")


def main() -> int:
    longest_ramp_s, longest_rev = plan(max(SPEEDS))
    limits = safety.Limits(
        max_speed=safety.PROTOCOL_MAX_SPEED,
        max_acc=ACC,
        window_counts=round(1.3 * longest_rev * REV),
        max_speed_run_s=longest_ramp_s + HOLD_S + 1,
    )
    results = []
    with bench_session("q4b_high_speed", limits) as s:
        s.motor.enable(True)
        time.sleep(0.5)
        for speed in SPEEDS:
            ramp_s, travel = plan(speed)
            ok = True
            for dir_bit in (1, 0):
                motor_0, ext_0 = s.positions()
                try:
                    samples, statuses = s.run_speed_timed(
                        dir_bit, speed, ACC, ramp_s + HOLD_S, stop_acc=ACC,
                        stop_timeout_s=ramp_s + 10,
                    )
                    s.wait_still(timeout_s=10)
                except BaseException:
                    ramped_abort(s, speed)
                    raise
                motor_1, ext_1 = s.positions()
                rpm = held_speed(samples)
                motor_rev = (motor_1 - motor_0) / REV
                # The external encoder counts the other way (Phase 1).
                gap_rev = motor_rev + ext_to_motor_counts(ext_1 - ext_0) / REV
                error = rpm / speed - 1
                line = (
                    f"speed {speed:4d} dir {dir_bit}: held {rpm:8.2f} RPM ({error * 100:+.2f}%)  "
                    f"travel {motor_rev:+9.2f} rev (planned {travel:.1f})  "
                    f"encoder gap {gap_rev * 360:+7.2f} deg  stop replies {statuses}"
                )
                print(line, flush=True)
                results.append(line)
                if abs(error) > TOLERANCE or abs(gap_rev) > MAX_ENCODER_GAP_REV:
                    ok = False
                    break
            if not ok:
                print(f"stopping the sequence at speed {speed}: outside tolerance")
                break
        # Back to the start, fast enough that a few revolutions take seconds.
        # After a sequence cut short, that can still be a long way.
        away_rev = abs(s.positions()[0] - s.start) / REV
        s.move_abs(300, 50, s.start)
        s.motor.wait_done(mks.MOVE_ABS_AXIS, timeout_s=away_rev / 300 * 60 + 30)
        s.wait_still()
        print(f"back at {s.positions()[0]} counts (start {s.start})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
