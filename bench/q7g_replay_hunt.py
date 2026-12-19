"""Question 7, root cause hunt: WHICH old stream command does the motor repeat?

q7f showed that the wrong-place move is an earlier stream command run again.
This script makes the repeated command identifiable and looks at what was
special about it.

The stream goes out in 1.6 s and back in 2.4 s, so the two commands that share
a target carry different speeds. The place where a wrong move ends gives the
target, and its top speed tells the two legs apart. For every stream command
the script records when it was sent, when its status 1 arrived, and whether a
status 2 was waiting, and prints those for the repeated command and its
neighbours.

Options (all optional, in this order):
    hz        stream rate                              default 500
    cases     how many streams                         default 10
    scale     stream size in revolutions               default 1.5
    follow    "move": ordinary move to the start 0.2 s after the stream
              "none": send nothing, just watch
              "stop": 0xF5 stop, wait for rest, then the move
              "estop": 0xF7, wait for rest, then the move
              "stop3": three immediate 0xF5 stops 50 ms apart, then the move
              "estop3": three 0xF7 50 ms apart, then the move
                                                       default move
    pacing    catchup, strict, ackgap or settle; see run_stream()
                                                       default catchup
    lead_ms   how far ahead of the path the targets are     default 0
    stall_ms  one deliberate pause in the stream            default 0
    offset    speed sent = path speed + offset              default 2

    python -m bench.q7g_replay_hunt 500 10 1.5 move catchup
"""

import json
import math
import sys
import time

from bench.q7b_wrong_move import go_from_rest
from bench.session import bench_session, emergency_stop_hard
from mks_driver import motor as mks
from mks_driver.units import COUNTS_PER_REV as REV

T_OUT, T_BACK = 1.6, 2.4
ACC = 100
FOLLOW_SPEED = 20


def path(t: float, scale: float) -> tuple[float, float]:
    """Return (counts from the start, RPM) at time t. Out fast, back slowly."""
    half = REV * scale / 2
    if t < T_OUT:
        w = math.pi / T_OUT
        return half * (1 - math.cos(w * t)), half * w * math.sin(w * t) * 60 / REV
    w = math.pi / T_BACK
    u = min(t - T_OUT, T_BACK)
    return half * (1 + math.cos(w * u)), half * w * math.sin(w * u) * 60 / REV


def run_stream(s, hz: int, scale: float, pacing: str, lead_ms: float = 0.0,
               stall_ms: float = 0.0, speed_offset: int = 2) -> list[dict]:
    """Send the stream, waiting for each status 1. Return one record per command.

    Pacing decides when a command may be sent:
        catchup  at its tick, or at once if the tick has passed (as in q7)
        strict   at least 1/hz after the previous command
        ackgap   strict, and at least 1 ms after the previous status 1 arrived
        settle   strict, and at least 5 ms after a status 1 that took over 3 ms
    All but catchup read the path at the real time, so a late command carries
    the current target and there is never a burst to make up for lost ticks.

    lead_ms: each command carries the target the path has lead_ms later, so the
        target stays that far ahead of where the motor is asked to be.
    speed_offset: each command's speed is the path's speed plus this. With a
        positive offset the motor can catch up with its target; with a
        negative one it cannot.
    stall_ms: one deliberate pause of this length before a single command,
        0.9 s into the return leg, where the stream runs at about 55 RPM.
    """
    m = s.motor
    ticks = []
    begin = time.monotonic()
    last_tx = last_ack = 0.0
    last_ack_ms = 0.0
    tick = 0
    stalled = False
    while True:
        due = begin + tick / hz
        if pacing != "catchup":
            due = max(due, last_tx + 1 / hz)
        if pacing == "ackgap":
            due = max(due, last_ack + 0.001)
        if pacing == "settle" and last_ack_ms > 3.0:
            due = max(due, last_ack + 0.005)
        delay = due - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        if stall_ms and not stalled and due - begin >= T_OUT + 0.9:
            time.sleep(stall_ms / 1e3)
            stalled = True
        t = tick / hz if pacing == "catchup" else time.monotonic() - begin
        t = min(t, T_OUT + T_BACK)
        _, rpm = path(t, scale)
        position, _ = path(min(t + lead_ms / 1e3, T_OUT + T_BACK), scale)
        speed = max(3, round(rpm) + speed_offset)
        target = round(position)
        completions = len(m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS))
        tx = time.monotonic()
        s.move_abs(speed, ACC, s.start + target, replace=True)
        last_ack = time.monotonic()
        last_ack_ms = (last_ack - tx) * 1e3
        ticks.append(dict(i=tick, tx=tx, ack_ms=last_ack_ms, speed=speed, target=target,
                          completions=completions, leg="out" if t < T_OUT else "back"))
        last_tx = tx
        tick += 1
        if t >= T_OUT + T_BACK:  # the final target has been sent
            return ticks


def describe(ticks: list[dict], end: int, top_rpm: float, t_end: float) -> None:
    """Print the stream command that matches a wrong move, and its neighbours."""
    near = [k for k in ticks if abs(k["target"] - end) <= 40]
    if not near:
        print("      no stream command has a target near that end point")
        return
    # Of the two legs, take the one whose speed fits the wrong move better. A
    # short wrong move cannot reach the old speed, so the choice may be open.
    legs = {}
    for k in near:
        legs.setdefault(k["leg"], []).append(k)
    for leg, group in legs.items():
        best = min(group, key=lambda k: abs(k["target"] - end))
        i = best["i"]
        print(f"      candidate on the {leg} leg: command {i}, sent {t_end - best['tx']:.3f} s before the "
              f"follow-up, speed {best['speed']}, target {best['target']:+d}")
        for k in ticks[max(0, i - 3):i + 4]:
            gap = (k["tx"] - ticks[k["i"] - 1]["tx"]) * 1e3 if k["i"] else 0.0
            mark = "  <--" if k["i"] == i else ""
            print(f"        #{k['i']:5d} gap {gap:5.2f} ms  ack {k['ack_ms']:5.2f} ms  speed {k['speed']:3d}  "
                  f"target {k['target']:+6d}  status 2 waiting {k['completions']}{mark}")


def main() -> int:
    arg = sys.argv[1:] + [None] * 8
    hz = int(arg[0] or 500)
    cases = int(arg[1] or 10)
    scale = float(arg[2] or 1.5)
    follow = arg[3] or "move"
    pacing = arg[4] or "catchup"
    lead_ms = float(arg[5] or 0)
    stall_ms = float(arg[6] or 0)
    speed_offset = int(arg[7] or 2)
    wrong = 0
    record = []  # everything needed to analyse the run again without the motor
    with bench_session("q7g_replay_hunt") as s:
        m = s.motor
        m.enable(True)
        time.sleep(0.5)
        print(f"{hz} Hz, {cases} cases, scale {scale}, follow-up {follow}, pacing {pacing}, "
              f"lead {lead_ms} ms, stall {stall_ms} ms, speed offset {speed_offset:+d}")
        for case in range(cases):
            go_from_rest(s, s.start)
            ticks = run_stream(s, hz, scale, pacing, lead_ms, stall_ms, speed_offset)
            time.sleep(max(0.0, ticks[-1]["tx"] + 0.2 - time.monotonic()))
            unread = len(m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS))
            t_end = time.monotonic()
            before = m.read_encoder() - s.start
            flushed = ""
            if follow in ("stop", "estop", "stop3", "estop3"):
                # Try to clear a kept command: stop first, then move normally.
                at_stop = m.read_encoder() - s.start
                if follow == "stop":
                    s.stop_move_abs(ACC)
                elif follow == "stop3":
                    # Three immediate stops 50 ms apart: the first ends the
                    # stream's motion, the others end whatever starts after it.
                    for _ in range(3):
                        s.stop_move_abs(0)
                        time.sleep(0.05)
                elif follow == "estop3":
                    emergency_stop_hard(m)
                elif unread == 0:  # 0xF7 answers "fail" if the motor is already at rest
                    m.emergency_stop()
                time.sleep(1.0)
                s.wait_still()
                m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)
                flushed = f"{follow} at {at_stop:+d}, 1 s later at {m.read_encoder() - s.start:+d}; "
                t_end = time.monotonic()
            if follow != "none":
                s.move_abs(FOLLOW_SPEED, ACC, s.start)
            # Watch the position until status 2 arrives (or 4 s with no follow-up).
            trail = []
            limit = t_end + (4.0 if follow == "none" else 12.0)
            while time.monotonic() < limit:
                if follow != "none" and m.bus.pending(m.can_id, mks.MOVE_ABS_AXIS):
                    break
                trail.append((time.monotonic(), m.read_encoder() - s.start))
                time.sleep(0.02)
            took = time.monotonic() - t_end
            if follow in ("stop", "estop", "stop3", "estop3"):
                time.sleep(2.5)  # a kept command would start now, after the completion
            s.wait_still()
            m.bus.drain(m.can_id, mks.MOVE_ABS_AXIS)
            end = m.read_encoder() - s.start
            top = max((abs(b[1] - a[1]) / REV / ((b[0] - a[0]) / 60) for a, b in zip(trail, trail[4:])),
                      default=0.0)
            gaps = [(b["tx"] - a["tx"]) * 1e3 for a, b in zip(ticks, ticks[1:])]
            is_wrong = abs(end) > 50
            wrong += is_wrong
            print(f"case {case + 1:2d}: motor {before:+6d} from target and "
                  f"{'still moving' if not unread else 'done'} at the end of the stream; "
                  f"{flushed}ends {end:+6d} after {took:.2f} s, top speed {top:5.1f}  "
                  f"{'WRONG PLACE' if is_wrong else 'ok'}   "
                  f"[gaps min {min(gaps):.2f} ms, under 1.7 ms: {sum(g < 1.7 for g in gaps)}, "
                  f"acks over 4 ms: {sum(k['ack_ms'] > 4 for k in ticks)}]", flush=True)
            record.append(dict(case=case + 1, hz=hz, scale=scale, follow=follow, pacing=pacing, lead_ms=lead_ms, stall_ms=stall_ms, speed_offset=speed_offset,
                               before=before, unread=unread, end=end, top=top, took=took,
                               t_end=t_end, ticks=ticks))
            if is_wrong:
                describe(ticks, end, top, t_end)
        go_from_rest(s, s.start)
        with open(f"{s.stem}.ticks.json", "x") as out:
            json.dump(record, out)
    print(f"{wrong} of {cases} ended in the wrong place")
    return 0


if __name__ == "__main__":
    sys.exit(main())
