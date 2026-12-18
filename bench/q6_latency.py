"""Bench question 6: how long does the motor take to reply?

Sends 500 encoder reads (0x31) one after another, then 500 status queries (0xF1),
and measures request-to-reply time in the driver's log. No motion.

The time includes this laptop's USB and slcan path in both directions, so it is
what a program on this setup sees, not the motor's own processing time.

    python -m bench.q6_latency
"""

import sys

from bench.analyze import load_can_log, percentile
from bench.session import bench_session

COUNT = 500


def main() -> int:
    with bench_session("q6_latency") as s:
        for _ in range(COUNT):
            s.motor.read_encoder()
        for _ in range(COUNT):
            s.motor.query_status()
        stem = s.stem
    log = load_can_log(stem)
    for cmd, name in ((0x31, "0x31 read encoder, 8-byte reply"), (0xF1, "0xF1 status, 3-byte reply")):
        frames = [f for f in log if f.data[0] == cmd]
        # Strictly alternating TX, RX: pair each request with the next frame.
        ms = [(rx.ns - tx.ns) / 1e6 for tx, rx in zip(frames[::2], frames[1::2]) if tx.tx and not rx.tx]
        span_s = (frames[-1].ns - frames[0].ns) / 1e9
        print(
            f"{name}: n={len(ms)}  min {min(ms):.2f}  median {percentile(ms, 0.5):.2f}  "
            f"p99 {percentile(ms, 0.99):.2f}  max {max(ms):.2f} ms   "
            f"({len(ms) / span_s:.0f} request-reply pairs per second back to back)"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
