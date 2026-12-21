# Findings

Results from the bench, each with its evidence. Unless a section says otherwise, tests
ran at speed 300 or less, acc 1-100, within 2 revolutions of the start. Question 4 went
to speed 3000; the homing tests ran on a rig with 270 degrees of travel.
Motor firmware V1.0.6, 16 subdivisions, SR_vFOC, 2000 mA.

## Read this first: seven things the manual does not tell you

1. **Status 2 ("complete") does not prove the motor is at its target.** While targets
   are streamed, the motor can keep one of the commands and run it a second time when
   its motion next ends, by itself, with nothing sent to it (question 7). It happened
   in about 5 streams of 6 at 500 Hz, 1 of 5 at 200 Hz, and never at 100 Hz or below.
   Always check the position with `0x31`.
2. **One emergency stop is not enough after a stream.** If the motor has kept a command,
   it starts that command as soon as the stop has taken effect. Send the stop three
   times, 50 ms apart (question 7).
3. **There are no abort frames.** A move that is replaced never reports anything. Only the
   last command completes (question 2).
4. **Never emergency-stop a homing run that started on the pressed switch.** The motor
   first backs off half a revolution. An emergency stop during that back-off left the
   motor unable to finish moves or to home until it was power-cycled, 2 times out of 2
   (homing, question 10).
5. **Never place a joint by "release, turn by hand, enable".** Absolute moves then run
   off in the direction of the hand turn, whatever target is sent, while the encoder
   reading stays right. Homing or a power cycle clears it; a stop does not ("Turning a
   released shaft").
6. **Stall protection releases a blocked shaft by itself after about one second** and
   tells the host only through status 0 on its next move. A joint on an arm is then
   free to fall ("Stall protection trips when the shaft is held").
7. **Below about 5 RPM the shaft moves one full step (1.8 degrees) at a time.** No way of
   sending commands smooths it ("Below about 5 RPM...").

## Recommended reply handling for streaming trajectories

For a trajectory server that streams `0xF5` targets:

1. **Keep CanRSP at its default** (respond on, active on). Turning respond off saves one
   3-byte frame per command and loses the only failure signal a command has.
2. **Read the status 1 of every command** before sending the next one to that motor. It
   arrives in about 1 ms (worst seen: 6 ms). No status 1 within, say, 20 ms means the
   motor or the bus is gone: stop.
3. **Ignore status 2 while streaming.** The motor sends one whenever it briefly catches
   up with the latest target, 10 to 27 times in a 4 s stream. In the driver,
   `move_abs(..., replace=True)` discards these, and raises if one of them is a failure.
4. **Stream at 50-100 Hz per motor, no faster.** Tracking stops improving at 100 Hz. The
   motor's habit of running a kept command again grows with the rate: 0 of 24 streams
   at 50 and 100 Hz, 2 of 10 at 200 Hz, 5 of 10 at 300 Hz, 64 of 80 at 500 Hz.
5. **End a trajectory like this:** send the final target, wait for status 2, wait 0.5 s,
   then check that the motor is at rest (`0xF1` = 1) and that `0x31` matches the target.
   A kept command starts within 0.1 s of the status 2, so this catches it.
6. **If the motor moves when it should not** (after status 2, or after a stop): send the
   `0xF5` stop form with acc 0 three times, 50 ms apart, then send the target again as
   an ordinary move and verify. In 10 of 10 tries this held the motor within 300 counts
   (7 degrees) and the move after it ended at its target. Use the same triple pattern
   for an emergency stop (`0xF7`).
7. **Take position feedback from `0x31`**, never from the commanded value. It replies in
   every CanRSP mode and agrees with the external encoder to 0.75 degrees.

Bus time on this setup (CANable with slcan firmware over USB): one request and its reply
take 1.0 ms (median). Per motor and tick, a move with its status 1 plus an encoder read
with its reply is about 2 ms if done one after the other, so 6 motors need about 12 ms:
roughly 80 Hz. Sending all six moves first and collecting replies afterwards should be
faster, and was not tested here.

## Bench questions 1-8 (Phase 4)

### 1. Which direction is positive?

**Positive counts turn the shaft counterclockwise, seen facing the motor's shaft end.**
A move of +4096 counts turned the external encoder by -600 counts (-4096 in motor units),
and that encoder was confirmed by hand to count up clockwise from the same view. This
agrees with the manual's `0x31` examples and contradicts the sentence above them.
Trace: `check_move_abs_01`.

In speed mode (`0xF6`), direction bit 1 counts up and 0 counts down (`check_speed_01`).

### 2. What happens when a move is replaced mid-way?

**Nothing is sent for the replaced move.** Every `0xF5` command is answered with status 1
after 1-2 ms. One status 2 follows, when the motor comes to rest at the last target.

| Case (`q2_retarget_01`) | Replies | Ends at |
|---|---|---|
| New target farther on | 1, 1, then 2 | New target |
| New target behind (reversal) | 1, 1, then 2 | New target, 4 counts off |
| Same target, lower speed | 1, 1, then 2 | Target |
| Five new targets 20 ms apart | 1 x 6, then 2 | Last target, 3 counts off |
| The identical command again | 1, 1, then 2 | Target |

- **At the moment of completion** (`q2_race_01`, second command swept from 40 ms before to
  40 ms after, in 4 ms steps): either the first move's status 2 arrived before the second
  command was sent, or it never came. It was never seen after the second command's
  status 1. A window under 1 ms where it could cross on the wire cannot be excluded.
- **A move with no distance to cover** still answers 1 and then 2, 0.2 to 15 ms apart
  (`q2_zero_move_01`).
- The stop form behaves the same way: see the Phase 3 table.

### 3. With CanRSP off, do reads still reply?

**Yes. Only replies to motion commands stop.** Trace: `q3_canrsp_01`.

| respond / active | `0x31` `0x32` `0x34` `0x39` `0x3E` `0xF1` | `0xF3` enable | `0x8C` and setting reads | `0xF5` move | Motor moved |
|---|---|---|---|---|---|
| 1 / 1 (default) | reply | reply | reply | 1, then 2 | yes |
| 0 / 1 | reply | reply | reply | none | yes |
| 1 / 0 | reply | reply | reply | 1 only | yes |
| 0 / 0 | reply | reply | reply | none | yes |

Not tested in these modes: `0xF6`, `0xF7` and homing. The setting was restored to 1 / 1
and read back. Whether it survives a power cycle was not tested.

### 4. Speed parameter against real speed

**Up to 150, the real speed is 0.4% to 1.8% above the parameter**, measured with the external
encoder over 0.2 s of steady running. Trace: `q45_speed_ramps_01`.

| Speed parameter | 30 | 60 | 90 | 100 | 120 | 150 |
|---|---|---|---|---|---|---|
| Measured RPM | 30.55 | 60.95 | 91.09 | 100.4-101.4 | 121.20 | 150.82 |

**From 200 to 3000 the real speed is 0.6% above the parameter**, the same in both
directions. Each speed was held for 1 s after a ramp at acc 100, with the bench limits
widened for this one test. Trace: `q4b_high_speed_01`.

| Speed parameter | 200 | 300 | 400 | 600 | 800 | 1000 | 1500 | 2000 | 2500 | 3000 |
|---|---|---|---|---|---|---|---|---|---|---|
| Measured RPM | 201.3 | 301.9 | 402.5 | 603.9 | 805.2 | 1006.4 | 1509.8 | 2012.7 | 2515.4 | 3017.3 |

- The motor reached 3000 RPM unloaded, on this supply. Under load the top speed may be lower.
- Every stop was answered with status 1, then status 2 at rest.
- Over runs of up to 1235 revolutions the two encoders stayed within 0.75 degrees of
  each other, so neither loses counts at 3000 RPM.
- The emergency stop was not tested at speed. The manual advises against an immediate
  stop above 1000 RPM (section 6.3).

### 5. Does acc follow the manual's formula?

**The slope does, within about 2%. The start and the end of the ramp do not.**

The manual: the speed changes by 1 RPM every (256 - acc) x 50 us.

| acc | Manual, RPM/s | Measured up | Measured down |
|---|---|---|---|
| 1 | 78.4 | 78.7 | 79.4 |
| 10 | 81.3 | 80.9 | 82.0 |
| 25 | 86.6 | 87.0 | 87.3 |
| 50 | 97.1 | 96.8 | 97.9 |
| 100 | 128.2 | 121-131 | 129-131 |

What the manual leaves out:

- **The motor jumps to about 20-30 RPM within about 25 ms**, and only then ramps. When
  stopping, it ramps down to about 30 RPM and then drops to zero. A commanded speed of 30
  was reached in 0.06 s at any acc.
- So the time to reach speed S is about (S - 25) / slope, not S / slope, and moves below
  about 30 RPM have no ramp at all.
- Across the whole allowed range, acc changes the slope by less than a factor of two.

### 6. How long does a reply take?

**About 1 ms.** 500 requests each, back to back. Trace: `q6_latency_01`.

| Command | Min | Median | 99% | Max |
|---|---|---|---|---|
| `0x31` (8-byte reply) | 0.69 ms | 0.96 ms | 1.63 ms | 3.94 ms |
| `0xF1` (3-byte reply) | 0.56 ms | 0.96 ms | 2.93 ms | 4.23 ms |

Measured in the driver, from before the send to after the receive, so it includes the
USB and slcan path both ways. About 950 request-reply pairs per second, one at a time.

### 7. Maximum useful command rate

**Useful up to about 100-200 Hz. Unsafe from 400 Hz.** A smooth path (one revolution out
and back in 4 s, peak 47 RPM) was streamed as `0xF5` commands carrying the path's speed
plus 2, acc 100. Trace: `q7_command_rate_01`.

| Rate | Sent | Status 1 received | Position error, RMS / max |
|---|---|---|---|
| 10 Hz | 41 | 41 | 24.4 / 39.2 deg |
| 20 Hz | 81 | 81 | 22.1 / 37.6 deg |
| 50 Hz | 201 | 201 | 14.2 / 28.6 deg |
| 100 Hz | 401 | 401 | 9.5 / 24.6 deg |
| 200 Hz | 801 | 801 | 9.3 / 23.8 deg |
| 500 Hz | 2001 | 2001 | 9.9 / 24.5 deg |
| 1000 Hz, replies not awaited | 4001 | 4001 | not valid, see below |
| 2000 Hz, replies not awaited | 8001 | **3845** | 14.8 / 31.7 deg |

- **Rate limit of the bus:** at 2000 Hz more than half the commands were never
  acknowledged, and no error was reported anywhere. 1000 Hz was fully acknowledged.
- **Tracking stops improving at 100 Hz.** The remaining error is mostly a delay of about
  35 ms (6 deg RMS is left after removing it). It comes from how the motor follows, not
  from the rate. Tuning the speed and acc sent with each command was not explored.
- **Late ticks:** at 500 Hz, 123 of 2001 commands started more than 1 ms late, because
  waiting for each status 1 takes 1-6 ms. At 200 Hz none were late.

#### The wrong-place move

After a fast stream, an ordinary move sent 0.2 s after the last streamed command, while
the motor was still creeping toward the stream's final target, **ran 8600 to 10900 counts
(190 to 240 degrees) in the opposite direction, stopped, and reported status 2.** The
command on the bus was correct (checked in the independent candump). Both encoders agree
on where the motor went. A following move from rest then went to the right place.

Counting every case in which the follow-up move was sent while the motor was still more
than about 100 counts short on the return leg:

| Stream rate | Ended in the wrong place | Traces |
|---|---|---|
| 400, 500 and 2000 Hz | 12 of 21 | `q7_command_rate_01`, `q7c_stream_then_move_01`, `q7e_stream_variants_01`, `q7f_wrong_move_probe_01`, `_03`, `_04` |
| 100 and 200 Hz | 0 of 21 | `q7_command_rate_01`, `q7c_stream_then_move_01`, `q7f_wrong_move_probe_05`, `_06` |

**What the motor does: it runs an old command from the stream again.** The probe
(`q7f_wrong_move_probe`) polled position, angle error and state every 20 ms:

1. The motor first carries out the follow-up move and reaches its target (within about
   100 counts), without sending status 2.
2. It then turns round and runs to a point the stream had passed earlier, at the speed
   the stream carried at that point, not at the follow-up move's speed.
3. It stops there and sends the one status 2.

In the case recorded in full, the angle error stayed under 110 counts throughout, so
the motor's controller was following its plan; the plan was wrong. Evidence that the plan is an old stream command:

| Stream | Follow-up speed | Ended at (counts from target) | Top speed seen | Speed the stream carried at that target |
|---|---|---|---|---|
| 1 rev, peak 49 | 30 | +9927 | 48 | 48 |
| 1 rev, peak 49 | 60 | +7264 | 50 | 49 |
| 1.5 rev, peak 73 | 20 | +20030 | 58 | 57 |
| 1.5 rev, peak 73 | 20 | +16118 | 71 | 69 |
| 1.5 rev, peak 73 | 20 | +22782 | 41 | 39 |
| 1.5 rev, peak 73 | 20 | +4308 | 45 | 56 (run too short to reach it) |
| 1.5 rev, peak 73 | 20 | +3876 | 43 | 54 (run too short to reach it) |

- **Which old command it picks is not predictable.** The end points are spread over the
  whole stream. In the first case the matching command had been sent 1.3 s or 3.1 s
  before the follow-up move (the path passes each point twice), hundreds of commands back.
- **No extra frame was on the bus.** Every command had been acknowledged, and both the
  driver's log and the candump show only the follow-up move.
- **The rate decides, not the lag.** With the larger stream the motor was still moving
  when the follow-up move was sent in all 24 tries: 5 of 8 went wrong at 500 Hz, 0 of 16
  at 100 and 200 Hz.
- **A move from rest afterwards works normally.**

What did **not** trigger it:

- Sending the follow-up move after the motor had completed and come to rest (3 of 3 ok,
  and 13 more in the probe runs where the motor had already arrived).
- A single replaced move at any speed tested, including speed 3 then 30 (12 of 12 ok,
  `q7b_wrong_move_01`).
- Bursts of up to 200 commands 1.2 to 5 ms apart with a fixed speed (26 of 26 ok,
  `q7d_burst_gap_01`).
- A fast stream with a fixed speed of 50, or without a reversal (6 of 6 ok, but in the
  fixed-speed runs the motor had already arrived).

#### Root cause, as far as it can be seen from outside

**The fault is a timing race inside the motor's firmware, between a move ending and a new
command arriving.** It cannot be fixed from the host; it can be made rare, detected, and
cleaned up. What supports that, with a larger stream (1.5 revolutions out in 1.6 s and
back in 2.4 s, so that every command can be told apart; `q7g_replay_hunt`):

- **No follow-up move is needed.** With nothing sent after the stream, the motor reached
  the final target and then ran the kept command by itself: 9 of 10 at 500 Hz
  (`q7g_replay_hunt_08`).
- **The kept command is one that arrived as the motor caught up with its target.** At
  that moment the motor brakes from about 60 to about 15 RPM and falls 1500 to 2000
  counts behind. The command sent then is the one it later runs again (its target
  matched the end point within 6 counts in 9 of 9 cases, `q7g_replay_hunt_02`).
  A stream whose speed value is below the path speed moves the event to the
  turnaround, where the target passes the motor: then the same command is repeated
  every time (10 of 12, end points within 9 counts of each other, `q7g_replay_hunt_09`).
- **It becomes more likely the faster commands arrive:**

  | Rate | 50 Hz | 100 Hz | 200 Hz | 250 Hz | 300 Hz | 500 Hz |
  |---|---|---|---|---|---|---|
  | Streams ending in the wrong place | 0 of 12 | 0 of 12 | 2 of 10 | 3 of 10 | 5 of 10 | 64 of 80 |

  The earlier "0 of 21 at 100-200 Hz" was with a smaller, slower stream. 200 Hz is not safe.
- **Host timing is not the cause.** At 500 Hz it made no difference whether late commands
  were sent in a burst (17 of 22), never closer than 2 ms (10 of 12), at least 1 ms
  after the previous reply (9 of 12), or 5 ms after any slow reply (11 of 12). Targets
  30 ms ahead of the path did not help either (8 of 12).
- **It is not the status 2 frame.** With CanRSP active off the motor sends no status 2,
  and still ran a kept command in 6 of 12 streams (`q7m_active_off_01`).
- **The motor was caught mixing the two events on the wire.** Once in 926,673 recorded
  frames it sent `F5 01 F8`: status 1 (the reply to a new command) with the checksum of
  status 2 (move complete), 0.17 ms after a normal status 1, while it was catching up
  with a slow target (`q7g_replay_hunt_17`, in both the driver's log and the candump).
  The two replies were being built at the same time in the same memory.
- **Short command sequences do not trigger it.** A move ending early followed by two
  commands, a reversal followed by one command or by a 0.6 s train, and a command just
  after a zero-distance move: 0 of 114 (`q7h_starve`, `q7i_reverse`,
  `q7j_reverse_train`, `q7k_arrival`). So the window is narrow, and what exactly has to
  coincide inside the motor is still not known.

**A kept command runs when the current motion ends, however it ends:**

| After the stream | What the motor did | Trace |
|---|---|---|
| Nothing sent | Reached the final target, then ran the kept command (9 of 10) | `q7g_replay_hunt_08` |
| One `0xF5` stop | Stopped, then ran the kept command (8 of 8 still moving when stopped) | `q7g_replay_hunt_10` |
| One emergency stop `0xF7` | Stopped, then ran the kept command (4 of the 5 recorded) | `q7g_replay_hunt_11`, `_12` |
| Three `0xF5` stops with acc 0, 50 ms apart | Moved at most 300 counts, then stayed. The next move was correct (10 of 10). | `q7g_replay_hunt_13` |
| Three `0xF7`, 50 ms apart | Moved at most 270 counts, then stayed. The next move was correct (10 of 10). | `q7g_replay_hunt_20` |

A kept command is used up when it has run. The bench session's automatic emergency stop
now sends `0xF7` three times for this reason.

**`0xF7` answers status 0 when the motor is already at rest** (3 of 3,
`q15_estop_at_rest_01`). The driver raises `MotorError` for it, as for any status 0.
The 1000 Hz trial in the table started from such a wrong place, so its tracking figures
are meaningless.

### 8. Does the motor's encoder match the external one?

**Yes, within 0.75 degrees, with no drift.** 40 moves to random targets within 1.5
revolutions, compared at rest. Trace: `q8_encoder_agreement_01`.

- Motor encoder against its target: 7 counts (0.15 deg) at most.
- Motor encoder against external encoder: mean -0.28 deg, standard deviation 0.27,
  range -0.74 to +0.13. Back at the start after 40 moves: 0.00.
- The external encoder resolves 0.15 deg. The difference varies with position, which
  would fit a slightly off-centre coupler; that was not checked.

## Encoder rig check (Phase 1)

The shaft was turned by hand, one turn at a time to a mark, with the motor unpowered.
Trace: `traces/phase1_one_turn.csv.gz` (90 s at 500 Hz).

| Hold | Expected | Measured | Difference |
|---|---|---|---|
| After 1 turn | 2400 | +2428 | 28 counts (4.2°) |
| Back at the mark | 0 | -1 | 1 count |
| 1 turn the other way | -2400 | -2400 | 0 |
| Back at the mark | 0 | +5 | 5 counts |

- **Scale:** 2400 counts per turn, as expected. The differences include how accurately a
  hand can stop at a mark, so they are not a measure of the encoder's accuracy.
- **Stream:** 45023 samples, 0 missed, `dropped=0`, `resyncs=0`.
- **Sign:** the instructed first turn was clockwise, seen from the encoder end looking
  toward the motor, and it counted up. The operator confirmed the direction.

## CAN bring-up (Phase 2)

Motor firmware V1.0.6 (from the OLED). The CANable V2 Pro runs slcan firmware, so it is a
serial port that `bench/setup_can.sh` attaches as `can0` at 500 kbit/s. Only read
requests were sent. Traces: `traces/phase2_bringup.candump.log` (raw `cansend`) and
`traces/phase2_read_only_check.log` (through `frame.py`).

All 29 requests were answered, every checksum was valid, and the interface counted no
errors. Replies arrived about 1 ms after the request (candump timestamps; a proper
latency measurement is bench question 6).

### Replies decoded

| Request | Reply data | Meaning |
|---|---|---|
| `31 32` | `31 00 00 00 00 00 00 32` | Encoder (int48) = 0 counts; later 1 |
| `F1 F2` | `F1 01 F3` | Status 1 = motor stopped |
| `34 35` | `34 01 36` | IO bit 0 (IN_1) = 1 with the limit switch released |
| `39 3A` | `39 FF FF FF FD 36` | Angle error = -3 (of 51200 per turn) |
| `3A 3B` | `3A 01 3C` | 1 = enabled |
| `3E 3F` | `3E 00 3F` | Stall protection not triggered |

### Settings read back (`00 <code>`, section 5.9)

| Code | Reply | Meaning |
|---|---|---|
| `82` | `05` | Work mode SR_vFOC |
| `83` | `07 D0` | Working current 2000 mA |
| `84` | `10` | 16 subdivisions |
| `88` | `00` | Stall protection **disabled** |
| `8A` | `02` | 500 kbit/s |
| `8B` | `01` | CAN ID 1 |
| `8C` | `01 01` | Respond on, active on |
| `90` | `00 00 00 3C 00 00` | Home: trigger low, direction CW, speed 60, EndLimit off, limit-switch mode |
| `94` | `00 00 20 00 01 90` | noLimit home: reverse 0x2000, current 400 mA |
| `9B` | `04` | Holding current 50% |
| `9E` | `00` | Limit remap off |

### Differences from the manual

- **`0x34` request checksum is `35`.** The motor answered `34 35`, which confirms that the
  manual's `3B` is a misprint.
- **`0x3B` replies with 2 payload bytes** (`3B 02 02 40`), where the manual shows 1. The
  meaning of the second byte is unknown. The driver does not use this command.
- **`0x39` replies with 4 payload bytes** (DLC 6), so the manual's "DLC 4" is wrong.
- **`0x94` holds 4 + 2 bytes** (DLC 8), so the manual's "DLC 6" is wrong.
- **noLimit homing current reads 400 mA** on this 42D. The manual gives 800 mA as the 42D
  default. It may have been changed on this motor before.

## Core commands (Phase 3)

Each command was run by a `bench/check_*.py` script at speed 60, acc 10. Every run has
three logs in `traces/`: the driver's frame log (`.can.csv`), an independent candump
(`.candump.log`) and the external encoder (`.encoder.csv.gz`). The driver's log and the
candump contain the same frames in the same order in all 7 runs.

| Command | Result | Trace |
|---|---|---|
| `0xF3` enable / disable | Acknowledged with status 1. `0x3A` reads 0 while disabled, 1 while enabled. The shaft did not move. | `check_enable_01` |
| `0xF5` move by 4096 counts and back | Motor encoder: +4096 and -4097. External encoder: 600 counts = 4096 motor counts, each way. | `check_move_abs_01` |
| `0xF5` stop form, acc 10 | Stopped after 0.34 rev of a 1 rev move. | `check_stop_move_01` |
| `0xF5` stop form, acc 0 | Stopped after 0.21 rev. | `check_stop_move_02` |
| `0xF6` speed mode, 60 | 60.44 and -60.42 RPM on the external encoder (0.7% high). | `check_speed_01` |
| `0xF7` emergency stop | At rest within 5 degrees, including up to 10 ms (3.6 degrees) of measuring delay. | `check_estop_01` |

### Reply sequences seen

| Command | Replies |
|---|---|
| `0xF5` move | Status 1 within 1-2 ms, status 2 when the target is reached. |
| `0xF5` stop form during a move, acc 10 | Status 1 at once, status 2 about 0.2 s later at rest. The interrupted move sends no completion of its own. |
| `0xF5` stop form during a move, acc 0 | Status 1 after 4 ms, status 2 about 1 ms after that. |
| `0xF6` run | Status 1 only. |
| `0xF6` stop, acc 10 | Status 1 at once, status 2 about 0.37 s later at rest. |
| `0xF7` during a speed run | Status 1 on `0xF7`. No further `0xF6` reply. |

### Other observations

- **Direction (first evidence for question 1):** positive motor counts turn the shaft
  counterclockwise, seen facing the motor's shaft end. The external encoder counts the
  other way: it is positive clockwise from that same view.
- **`0xF6` direction bit:** 0 makes the motor's encoder count down, 1 makes it count up.
  The manual calls 0 "CCW", which contradicts its own `0x31` examples, where CCW counts up.
- **After `0xF7`** the motor stays enabled (`0x3A` = 1), reports status 1, and accepts the
  next move with no further step.
- **Ramps look faster than the manual's formula.** A 4096-count move at speed 60, acc 10
  completed in 0.52 s. The formula in section 6.1 gives about 0.86 s. Explained in
  question 5: the motor jumps to about 25 RPM before it ramps.

## Homing with a limit switch (Phase 5)

Rig: a mechanical switch on `IN_1`, reading 0 when free and 1 when pressed. The shaft
may only turn 270 degrees away from the switch, and homing must run clockwise (seen
from the shaft end), which is the direction of negative counts. All homing ran at
speed 10 under a host watchdog (`bench/h2_home.py`).

Stored settings used (`0x90`): trigger high, homeDir 1, speed 10, EndLimit 0.

### 9. Which level and which direction?

- **Trigger level:** with trigger = high the motor stops when `IN_1` goes 0 to 1.
- **The manual's direction names are reversed on this motor.** homeDir 0 ("CW" in the
  manual) turned the shaft towards positive counts, away from the switch; the watchdog
  stopped it after 5 degrees (`h2_home_01`). homeDir 1 ("CCW") homes towards negative
  counts (`h2_home_02`). Check the direction with a watchdog before trusting it.

### 10. What does go home (`0x91`) reply, and what does the motor do?

Homing that starts away from the switch (44 runs, from 15 to 90 degrees away):

1. Reply status 1 within 1 ms. `0xF1` reads 5 (homing) from then on.
2. The shaft runs at the stored speed (measured 9.4 RPM for speed 10).
3. When `IN_1` changes, the motor stops. It overshoots by about 27 counts (0.6 degrees)
   and settles back; one run swung 100 counts past and the switch chattered.
4. About 2 s later the encoder is set to 0 at the resting position, `0xF1` returns to 1
   and status 2 is sent. The shaft rests on the pressed switch, still energised.

- **Status 2 is not guaranteed.** 2 of the 44 runs homed and zeroed correctly but never
  sent status 2 (`h3_repeat_03`, `h3_repeat_04` run 11). Watch `0xF1` as well: homing is
  over when it has left 5.
- **Homing that starts on the pressed switch backs off half a revolution.** The motor
  turns the other way by 8192 counts (180 degrees) past the point where the switch
  releases, which was after 80 counts, and only then turns round and homes. The whole
  run takes 8.1 s at speed 10 and ends with status 2 (4 of 4, `h3_repeat_05`,
  `h3_repeat_06`, `h4_end_limit_01`). A rig must have that much free travel.
- **An emergency stop during the back-off breaks the motor until it is power-cycled**
  (2 of 2, `h3_repeat_01` run 19, `h3_repeat_04` run 19). Afterwards:
  - moves (`0xF5`) run to their target but never send status 2 (6 of 6),
  - go home answers status 1, `0xF1` reads 5, and the shaft does not move (6 of 6),
  - set zero (`0x92`) is not answered and does nothing,
  - restart (`0x41`) answers status 1 but does not clear it; the encoder keeps its value.
  Reads still work. Storing the settings again, disabling and enabling the shaft, and
  releasing protection did not help. An emergency stop during the approach (1 run) or
  during the 2 s wait at the end (1 run) did no harm.

### 11. How repeatable is the home position?

The external encoder is never zeroed, so its reading at home shows the repeatability.
Over all 44 approach runs, including across two power cycles, it read between 4 and 8
of its counts: a spread of 0.6 degrees, measured with a resolution of 0.15 degrees.
The readings drift slowly up and down through that band from run to run instead of
scattering, so part of it may come from the rig. The start distance (15 to 90 degrees)
made no visible difference. Traces: `h3_repeat_01`, `h3_repeat_04`, `h3_repeat_06`.

### 12. What does EndLimit = 1 change?

One run, `h4_end_limit_01`. After storing EndLimit = 1 and homing:

- **The shaft is released after homing** (`0x3A` reads 0), as the manual says.
- **A move into the pressed switch is refused:** status 1, then status 3, no motion.
- **A move away works** and energises the shaft again.
- **A move back to a target past the switch stops at the switch** and releases the
  shaft, but reports status 2 (complete), not 3, although the target was not reached.
- **After that the positions no longer agreed.** A second move into the switch
  reported status 2 without moving, and the next move to 500 ended at 543.

EndLimit = 0 was then stored again and the motor homed normally. Recommendation: leave
EndLimit off and limit the range in software. The mismatch was seen once and not
investigated.

A possible cause, found later and not tested here: in this run the shaft was released
while positions were still being commanded, and a released shaft that moves makes
absolute moves disagree with the encoder (see "Turning a released shaft").

### 13. Homing against a hard stop (noLimit)

Not tested. This rig's only stop is the switch itself, which would break. The command
to set it up (`0x94`) is in the driver, built from the manual and never sent.

### Stall protection (`0x88`)

Now ON in the motor's flash (it was off for Phases 1-6). It never tripped during
homing. It reacts only after the shaft is blocked, so it does not replace the watchdog.
What a trip looks like is in "Stall protection trips when the shaft is held".

## Extra reads and settings (Phase 6)

Traces: `check_extras_02`, `q14_speed_reading_01`, `configure_motor_01`.

- **The speed reading (`0x32`) is too slow for control.** It is the average speed over
  about one second, and it only changes about once per second. After a start or stop it
  is wrong for 1 to 2 s: it read 11 while the motor ran at a steady 60, and 45 for a
  second after the motor had stopped. Once settled it is right (60 at 60 RPM, 30 at 30)
  and its sign follows the encoder. For a live speed, difference two `0x31` readings.
- **Angle error (`0x39`)** is 0 at rest and stayed within 195 units (1.4 degrees) during
  30 RPM runs with ramps. The unit is 1/51200 of a revolution, not encoder counts.
- **Stall protection state (`0x3E`)** reads 0. Protection was off on this motor then, so
  a tripped state was not seen here. It was seen later: see "Stall protection trips when
  the shaft is held".
- **Release protection (`0x3D`) answers status 0 when nothing is tripped.** The driver
  raises `MotorError` for it, as for any status 0. Releasing a real trip was not tested.
- **Set zero (`0x92`)** makes the current position read 0 without moving the shaft
  (external encoder: 0 counts of movement, twice). Moves afterwards use the new zero.
  Its reply takes 27 to 34 ms, against 1 ms for other commands, so allow for that.
  Whether the zero survives a power cycle was not tested. Trace: `check_set_zero_01`.
- **Not sent to the motor:** set working current (`0x83`) and set work mode (`0x82`).
  They are built from the manual's layout and tested against synthetic replies only,
  because the motor already holds the standard values. Set CanRSP (`0x8C`) was sent in
  question 3.

## Turning a released shaft (found from a ROS node, after v0.1.0)

Traces: `ros_handturn_01` (the fault), `ros_handturn_02_after_power_cycle` (the same
move working), `ros_handturn_03_home_clears` and `ros_handturn_04_home_clears` (homing
brings the two back together; see the end of this section). All are the driver's frame
log only; there is no candump for these runs. One trial each for 01 and 02.

**After the shaft is turned by hand while released, absolute moves (`0xF5`) no longer
agree with the encoder reading (`0x31`).** The sequence, with the motor freshly powered
(encoder reading -1):

1. `0xF3` disable. The reading moved to 21.
2. The shaft was turned by hand to a mark. The reading followed, to 6254 (+137.4 degrees).
3. `0xF3` enable. The shaft locked where it was: one 20 ms sample 1.5 degrees off, back
   within 0.07 degrees 0.1 s later. It did **not** return to its old position.
4. `0xF5` moves streamed at 50 Hz, speed 1 to 7, acc 100, every target between 6254 and
   6270, that is, within 16 counts of the reading.

The motor ran away from those targets in the positive direction at about the commanded
speed: the reading went from 6254 to 6710 in 0.48 s, until the stop form was sent. It
answered status 1, then status 2, to every one of those moves while doing so. The
external encoder agreed with the motor's reading throughout (0.09 degrees apart at the
end), so the reading was right and the move was wrong.

The likely explanation, from outside: the position that absolute moves work from did not
follow the hand turn, so "go to 6254" was taken as a move of about +6233 counts. This was
not measured directly, and it was not tested whether the run would have ended after
exactly that distance.

After a power cycle with the shaft at the same mark, the reading was 0 and the same
stream (targets 0 to 522, speed 1 to 2) was followed correctly. Final error:
0.03 degrees on the motor's encoder and 0.06 degrees on the external one.

What to do about it:

- Do not use "release, turn by hand, enable" to place a joint. Place it with the motor
  unpowered, or drive it there.
- If a released shaft has been turned, home the motor (`0x91`) or power-cycle it before
  the next `0xF5`. A stop does not help.
- Not tested: whether set zero (`0x92`) or a speed-mode run brings the two back
  together; whether small turns give small errors; relative moves.
- Also seen here: **the encoder reading restarts at 0 (within 1 count) when the motor is
  powered on**, twice out of twice.

### Homing clears it (two trials)

Tested with a script on the driver, with the motor homed beforehand (reading 0 at the
limit switch) and holding. Each trial: `0xF3` disable, the shaft turned by hand,
`0xF3` enable, two small `0xF5` moves (100 counts, speed 3, acc 100) each stopped by
the script once it had gone 250 counts wrong, then `0x91`, then four `0xF5` moves.

| | Trial 1 (`ros_handturn_03`) | Trial 2 (`ros_handturn_04`) |
|---|---|---|
| Reading when released | 9508 | 6142 |
| Turned by hand | -1885 counts (-41.4 degrees) | +1381 counts (+30.3 degrees) |
| First `0xF5`, 100 counts in the negative direction | ran on in the negative direction past the target; at rest 395 counts from its start | ran in the POSITIVE direction; at rest 236 counts from its start |
| Second `0xF5`, the same again | ran on past the target again (348 counts) | ran the wrong way again (282 counts) |
| `0x91` | status 2 after 4.5 s; reading 0, IN_1 active | status 2 after 4.9 s; reading 0, IN_1 active |
| `0xF5` to 500, 600, 3000, 6143 (speed 3, 3, 6, 9) | arrived: -1, -4, -5, -1 counts | arrived: -1, -4, -4, -1 counts |

What this shows:

- **The motor runs off in the direction of the hand turn, whatever direction was asked
  for.** In trial 2 a move of -100 counts ran positive. This fits the explanation above:
  the position that absolute moves work from stays where the shaft was released, so
  "go to 7422" from a remembered 6142 is a move of +1280.
- **Stopping the move does not clear it.** The second move went wrong in the same way.
- **Homing clears it.** After `0x91` every absolute move arrived within 5 counts
  (0.11 degrees). No power cycle was needed.
- The external encoder agreed with the motor's reading at every resting place of both
  trials, within 0.25 degrees (trial 1) and 0.45 degrees (trial 2).

The runs were stopped with the stop form of `0xF5` and then `0xF7` three times; the
motor, already at rest, answered status 0 to those, as it does whenever it is already at rest.

## An extra reply with one byte changed (found from a ROS node, after v0.1.0)

Trace: `ros_bad_checksum_01` (the driver's frame log, last 380 frames of the run; the
bad frame is its last line).

During a slow streamed move, one encoder request was answered twice. First the correct
reply, `31 ff ff ff ff f2 85 a5`, and directly after it a second frame,
`31 ff f8 ff ff f2 85 a5`: the same reply with one byte changed and the checksum left
as it was, so the checksum no longer matched. Nothing had been sent in between. The
interface counted no CAN errors. Where the second frame came from (motor, adapter
firmware or the serial link of the slcan adapter) is not known. It was the first such
frame in about 270,000 received that day.

The driver did what it promises: the reader stopped and every later call raised
`BusError`. For a program that must keep running, `Bus(drop_bad_checksums=True)` now
drops and counts such a frame instead; the default is unchanged. In this case the real
reply had already arrived, so with that setting nothing would have been lost.

## Stall protection trips when the shaft is held (found from a ROS node, after v0.1.0)

Traces: `ros_stall_trip_01` (the driver's frame log from 2.5 s before the refusal to
1.5 s after it), `ros_stall_trip_02_state` (the first reads of the next program run,
motor still powered).

Stall protection (`0x88`) was on. A move was streamed at 50 Hz (`0xF5`, speed 5 to 6,
acc 100, targets moving at about 0.1 rad/s) and the shaft was held by hand.

1. The encoder reading stopped following and stood still within 0.5 degrees for 1.1 s,
   while the targets moved on to 4.8 degrees ahead. The motor still answered every move
   with status 1.
2. Then one move was answered with **status 0** (`f5 00 f6`). The driver raises
   `MotorError` for it.
3. Emergency stop (`0xF7`), sent three times directly after, was answered with status 0
   each time, as for a motor at rest.
4. The shaft was free: the hand that had been holding it pushed it 81 degrees within
   0.17 s. The encoder reading followed (5109 to 8808).
5. Read afterwards: `0x3A` (enabled) = 0, `0x3E` (protection) = **1**, `0xF1` = 1.

So a blocked shaft is released by the motor itself after about one second, and a host
learns of it only from the status 0 of its next move, or by reading `0x3E` or `0x3A`.
A host that is not sending moves at that moment is told nothing. On an arm, the joint is
then free and will fall.

After a power cycle the motor was enabled again, protection read 0, and homing and moves
worked normally. Not tested: `0x3D` (release protection) on a real trip; whether moves
are right afterwards without a power cycle, given that the free shaft was turned (see
"Turning a released shaft"); how the trip time depends on speed and current.

One more number from the same run: an external encoder on the shaft read up to 3 degrees
less travel than the motor's own encoder while the shaft was being held, and agreed
again within 0.2 degrees after the next homing. That is the rig's coupling giving under
load, not the motor.

## Below about 5 RPM the shaft moves one full step at a time (measured after v0.1.0)

Trace: `lowspeed_01` (the driver's frame log of all 25 moves; no candump). One run.
The motor as configured above: SR_vFOC, 2000 mA, acc 100, direct drive with only a
light pointer on the shaft. The encoder was read with `0x31` every 20 ms. Each move
started from 5000 counts.

**At low speed the motor does not turn evenly. It rests, creeps, and snaps forward,
once per full step (1.8 degrees, 82 counts), and it does so by itself: one plain
`0xF5` move shows it as much as a stream of them.**

Plain moves, one `0xF5` to a target 2600 counts away, nothing else sent:

| Speed | Mean speed measured | Ripple (spread of the speed / its mean) | Time standing still | Longest standstill | Largest step in 20 ms |
|---|---|---|---|---|---|
| 1 RPM | 1.01 RPM | 1.57 | 46 % | 200 ms | 49 counts |
| 2 RPM | 1.96 RPM | 1.26 | 35 % | 80 ms | 65 counts |
| 3 RPM | 3.04 RPM | 1.05 | 21 % | 40 ms | 71 counts |
| 5 RPM | 4.94 RPM | 0.95 | 6 % | 20 ms | 76 counts |
| 8 RPM | 8.51 RPM | 0.74 | 0 % | none | 117 counts |

("Standing still" is a change of at most 1 count between two readings.)

- The mean speed is right. Only the evenness is poor.
- The resting places are a median of 78 to 80 counts apart at 1 and 2 RPM, and they sit
  at the same place within each 81.92-count full step (clustering 0.77 and 0.65 on a
  scale where 1 is "always the same place" and 0 is "anywhere"). They do not line up
  with the 4-step electrical cycle (0.21, 0.22).
- A largest step of 49 counts in 20 ms at 1 RPM is about 9 RPM for that moment.
- From 8 RPM the shaft no longer stops, but its speed still varies (ripple 0.74).

The same motion as a stream of `0xF5` at 50 Hz, the target moving at a steady 0.48,
0.95, 1.91 and 2.86 RPM, commanded five ways:

| How | Ripple at 0.48 / 0.95 / 1.91 / 2.86 RPM |
|---|---|
| Target = where the shaft should be now; speed rounded up, plus a share of the lag | 1.39 / 1.53 / 1.33 / 1.09 |
| The same with the target 0.1 s ahead | 1.41 / 1.64 / 1.31 / 1.07 |
| The same with the target 0.3 s ahead | 1.39 / 1.68 / 1.31 / 1.11 |
| Target 1 s ahead; speed switched between the whole RPM below and above | 1.95 / 1.60 / 1.38 / 1.15 |
| Target 0.3 s ahead, sent at 10 Hz instead of 50 | 1.95 / 1.91 / 1.59 / 1.39 |

None is better than the plain move at the same speed, so the stepping does not come
from how the commands are sent. The shaft's position stayed within about 55 to 120
counts peak to peak of where it should be in all of them.

What this means for a program: it cannot smooth this out with its commands. For
smooth slow motion of a joint, gear the motor so that it runs above about 5 RPM, or
expect steps of up to 1.8 degrees of motor angle. Not tested: other working currents,
the motor's control gains, other work modes, a shaft with real inertia or load. All
but the last are stored settings.

## Errors in the manual

Manual: "MKS SERVO42D/57D_CAN", file V1.0.6 (its title page says V1.0.5).

### Confirmed by calculation

Checked against the manual's own checksum rule; see `MANUAL_MISPRINTS` in
`tests/test_frame.py`. Every other complete CAN example frame in the manual is correct.

| Section | Printed | Correct |
|---|---|---|
| 5.1, read IO status `0x34` | checksum `3B` | `35` |
| 6.7, relative move `01 F4 02 58 02 FF C0 00 09` | checksum `09` | `10` |

### Inconsistent in the text

| Section | Problem |
|---|---|
| 5.1, `0x31` and `0x35` | The text says a clockwise turn adds 0x4000. The worked examples right below it say a counterclockwise turn does. Measured: counterclockwise adds (question 1). |
| 6.4, `0xF6` direction | "dir 0/1 (CCW/CW)". Measured: 0 counts down, 1 counts up, so 0 is clockwise by the `0x31` convention. |
| 6.1, acceleration | Describes a ramp from 0. Measured: a jump to about 25 RPM, then the ramp (question 5). |
| 5.5, `0x9A` command | DLC is given as 5, but the fields add up to 6. |
| 7.4, speed mode example | `01 F6 01 40 02 3A` is described as 600 RPM. 0x140 is 320, as section 6.4 says for the same frame. |
| 5.2, `0x8C` example | `FA 01 FD ...` is a frame of the RS485 version, not a CAN frame. |
