"""Bench questions 4 and 5: real speed, and the shape of the acceleration ramp.

Each run: move to one side of the start, run in speed mode (0xF6) toward the
other side, hold the speed briefly, stop with the same acc. The external
encoder gives the speed; the frame log gives the moment of each command, on the
same clock.

The run length is predicted from the manual's formula before it is sent, and a
run that would not fit inside the +/-2 revolution window is refused. That limits
this test to about 150 RPM at acc 100.

    python -m bench.q45_speed_ramps                                  record and analyse
    python -m bench.q45_speed_ramps traces/q45_speed_ramps_01        analyse a recording
"""

import sys
import time

from bench.analyze import load_can_log, load_encoder_log
from bench.encoder_reader import COUNTS_PER_REV as EXT_REV
from bench.session import bench_session
from mks_driver import motor as mks
from mks_driver.units import COUNTS_PER_REV as REV

# (speed, acc). First block: one speed, several acc (question 5).
# Second block: several speeds at the steepest allowed ramp (question 4).
RUNS = [(100, 1), (100, 10), (100, 25), (100, 50), (100, 100)] + [
    (30, 100), (60, 100), (90, 100), (120, 100), (150, 100)
]
HOLD_S = 0.3
JUMP_RPM = 28  # seen in Phase 3: the motor jumps to about this speed, then ramps
MAX_HALF_TRAVEL_REV = 1.85


def manual_slope(acc: int) -> float:
    """RPM per second from section 6.1: one RPM every (256 - acc) x 50 us."""
    return 1.0 / ((256 - acc) * 50e-6)


def plan(speed: int, acc: int) -> tuple[float, float]:
    """Return (run time in s, predicted travel in rev) for one run."""
    ramp_s = max(0.0, speed - JUMP_RPM) / manual_slope(acc)
    ramp_rev = (speed + JUMP_RPM) / 2 / 60 * ramp_s
    return ramp_s + HOLD_S, 2 * ramp_rev + HOLD_S * speed / 60


def fit_slope(points: list[tuple[float, float]]) -> float:
    """Least-squares slope of y over x."""
    n = len(points)
    mean_x = sum(x for x, _ in points) / n
    mean_y = sum(y for _, y in points) / n
    return sum((x - mean_x) * (y - mean_y) for x, y in points) / sum((x - mean_x) ** 2 for x, _ in points)


def analyse(rows, run_ns: int, stop_ns: int, speed: int, acc: int) -> str:
    """Measure one run. rows are (host_ns, esp_us, count) encoder samples."""
    # End before the move that positions the motor for the next run can start.
    ramp_down_s = speed / manual_slope(acc) + 0.25
    seg = [r for r in rows if run_ns - 50e6 <= r[0] <= stop_ns + ramp_down_s * 1e9]
    # Speed over a 40 ms window, on the ESP32's clock, as (seconds, |RPM|).
    half = 10
    vel = []
    for i in range(half, len(seg) - half):
        a, b = seg[i - half], seg[i + half]
        rpm = (b[2] - a[2]) / EXT_REV / ((b[1] - a[1]) / 60e6)
        vel.append(((seg[i][0] - run_ns) / 1e9, abs(rpm)))
    stop_s = (stop_ns - run_ns) / 1e9

    steady = [r for r in seg if stop_ns - 0.2e9 <= r[0] <= stop_ns - 0.02e9]
    steady_rpm = abs(fit_slope([(r[1] / 60e6, r[2] / EXT_REV) for r in steady]))

    low, high = JUMP_RPM + 12, 0.9 * speed
    up = [(t, v) for t, v in vel if 0 < t < stop_s and low <= v <= high]
    down = [(t, v) for t, v in vel if t > stop_s and low <= v <= high]
    up_slope = f"{fit_slope(up):7.1f}" if len(up) > 20 else "    n/a"
    down_slope = f"{-fit_slope(down):7.1f}" if len(down) > 20 else "    n/a"
    reach = next((t for t, v in vel if v >= 0.97 * speed), float("nan"))
    at_60ms = next(v for t, v in vel if t >= 0.06)
    return (
        f"steady {steady_rpm:7.2f} RPM ({(steady_rpm / speed - 1) * 100:+.2f}%)  "
        f"ramp up {up_slope} down {down_slope} RPM/s  "
        f"speed 60 ms after start {at_60ms:5.1f}  reaches 97% after {reach:.2f} s"
    )


def record() -> str:
    """Run the motor through RUNS and return the stem of the logs."""
    with bench_session("q45_speed_ramps") as s:
        s.motor.enable(True)
        time.sleep(0.5)
        side = -1
        for speed, acc in RUNS:
            seconds, travel = plan(speed, acc)
            if travel / 2 > MAX_HALF_TRAVEL_REV:
                raise RuntimeError(f"run {speed}/{acc} needs {travel:.2f} rev; refused")
            s.move_abs(60, 10, s.start + side * round(travel / 2 * REV))
            s.motor.wait_done(mks.MOVE_ABS_AXIS, 15.0)
            s.wait_still()
            # dir_bit 1 counts up (Phase 3), so it runs from the low side upward.
            s.run_speed_timed(1 if side < 0 else 0, speed, acc, seconds, stop_acc=acc)
            s.wait_still(timeout_s=6.0)
            position, _ = s.positions()
            print(f"speed {speed} acc {acc}: planned {travel:.2f} rev, "
                  f"ended {(position - s.start) / REV:+.2f} rev from the start")
            side = -side
        s.return_to_start()
        return str(s.stem)



def main() -> int:
    # With a stem as argument, re-analyse that recording instead of moving the motor.
    stem = sys.argv[1] if len(sys.argv) > 1 else record()
    rows = load_encoder_log(stem)
    f6 = [f for f in load_can_log(stem) if f.tx and f.data[0] == mks.SPEED_MODE]
    print("\nmanual slope = 1 / ((256 - acc) x 50 us)")
    for (speed, acc), run, stop in zip(RUNS, f6[::2], f6[1::2]):
        print(f"speed {speed:3d} acc {acc:3d} (manual {manual_slope(acc):6.1f} RPM/s): "
              + analyse(rows, run.ns, stop.ns, speed, acc))
    return 0


if __name__ == "__main__":
    sys.exit(main())
