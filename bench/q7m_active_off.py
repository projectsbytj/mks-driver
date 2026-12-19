"""Question 7, avoidance: does the fault need the motor's "complete" replies?

With CanRSP set to respond on, active off, the motor acknowledges every
command with status 1 and never sends status 2. This script streams exactly as
q7g does (500 Hz by default, which goes wrong about 5 times in 6 with the
default setting) and checks whether the motor still repeats an old command.

It CHANGES A STORED SETTING (0x8C) for the duration of the run and restores
respond on, active on at the end, also after an error, then reads it back.

    python -m bench.q7m_active_off [hz] [cases]
"""

import sys
import time

from bench.q7g_replay_hunt import run_stream
from bench.session import bench_session
from mks_driver import motor as mks


def settle(s, target: int) -> None:
    """Move to `target` and wait, without relying on status 2."""
    m = s.motor
    m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)
    s.move_abs(60, 10, target, replace=True)
    end = time.monotonic() + 20
    time.sleep(0.2)
    while m.query_status() != 1:
        if time.monotonic() > end:
            raise TimeoutError("the motor did not stop")
        time.sleep(0.05)
    s.wait_still()
    position = m.read_encoder()
    if abs(position - target) > 50:
        raise RuntimeError(f"move ended at {position}, not {target}")


def main() -> int:
    hz = int(sys.argv[1]) if len(sys.argv) > 1 else 500
    cases = int(sys.argv[2]) if len(sys.argv) > 2 else 12
    wrong = 0
    with bench_session("q7m_active_off") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        before = m.read_setting(mks.SET_RESPOND)
        print(f"respond/active before: {before.hex(' ')}")
        try:
            m.set_respond(True, False)
            print(f"respond/active for the test: {m.read_setting(mks.SET_RESPOND).hex(' ')}")
            for case in range(cases):
                settle(s, s.start)
                ticks = run_stream(s, hz, 1.5, "strict")
                time.sleep(0.2)
                at_end = m.read_encoder() - s.start
                trail = []
                until = time.monotonic() + 4.0
                while time.monotonic() < until:
                    trail.append(m.read_encoder() - s.start)
                    time.sleep(0.02)
                s.wait_still(timeout_s=10.0)
                replies = [f.payload[0] for f in m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)]
                end = m.read_encoder() - s.start
                ok = abs(end) <= 50
                wrong += not ok
                print(f"case {case + 1:2d}: {len(ticks)} commands, {at_end:+5d} from target 0.2 s after the "
                      f"stream, ends {end:+6d}, status 2 frames seen {replies.count(2)}  "
                      f"{'ok' if ok else 'WRONG PLACE'}", flush=True)
            settle(s, s.start)
        finally:
            m.bus.drain(m.can_id, mks.SET_RESPOND)
            m.set_respond(True, True)
            print(f"respond/active restored: {m.read_setting(mks.SET_RESPOND).hex(' ')}")
    print(f"{wrong} of {cases} ended in the wrong place")
    return 0


if __name__ == "__main__":
    sys.exit(main())
