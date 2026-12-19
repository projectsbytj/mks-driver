"""How does the motor's speed reading (0x32) behave over time?

check_extras showed readings that did not match the real speed (10 while
running at 60, and -47 at rest just after a run). This script polls 0x32 every
50 ms through a run at a constant speed and for 3 s after the stop, next to
the real speed from the external encoder.

Result (firmware V1.0.6): the reading is the average speed over about one
second, and it only changes about once per second. It is 1 to 2 s behind.

    python -m bench.q14_speed_reading [speed]
"""

import sys
import time

from bench.encoder_reader import COUNTS_PER_REV as EXT_REV
from bench.session import bench_session

ACC = 10
RUN_S = 2.8


def main() -> int:
    speed = int(sys.argv[1]) if len(sys.argv) > 1 else 60
    with bench_session("q14_speed_reading") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        rows = []

        def sample(label: str) -> None:
            a = s.encoder.latest()
            reading = m.read_speed()
            time.sleep(0.05)
            b = s.encoder.latest()
            # External encoder counts the other way from the motor's.
            real = -(b.count - a.count) / EXT_REV / ((b.esp_us - a.esp_us) / 60e6)
            rows.append((time.monotonic(), label, reading, real))

        def poll(seconds: float, label: str) -> None:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                sample(label)

        t0 = time.monotonic()
        poll(0.3, "rest")
        s.run_speed_timed(1, speed, ACC, RUN_S, stop_acc=ACC, on_poll=lambda: sample("run"))
        poll(3.0, "stopped")
        for t, label, reading, real in rows:
            print(f"{t - t0:6.2f} s  {label:8s} 0x32 reads {reading:6d}   real {real:8.1f} RPM")
        s.return_to_start()
    return 0


if __name__ == "__main__":
    sys.exit(main())
