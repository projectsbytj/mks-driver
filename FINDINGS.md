# Findings

Results from the bench, each with its evidence. Limits so far: speed 60, acc 10, within 2 revolutions of the start.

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
  completed in 0.52 s. The formula in section 6.1 gives about 0.86 s. Not yet
  investigated; this is bench question 5.

## Errors in the manual

Manual: "MKS SERVO42D/57D_CAN", file V1.0.6 (its title page says V1.0.5).

### Confirmed by calculation

Checked against the manual's own checksum rule; see `MANUAL_MISPRINTS` in
`tests/test_frame.py`. Every other complete CAN example frame in the manual is correct.

| Section | Printed | Correct |
|---|---|---|
| 5.1, read IO status `0x34` | checksum `3B` | `35` |
| 6.7, relative move `01 F4 02 58 02 FF C0 00 09` | checksum `09` | `10` |

### Inconsistent in the text, to be settled on the bench

| Section | Problem |
|---|---|
| 5.1, `0x31` and `0x35` | The text says a clockwise turn adds 0x4000. The worked examples right below it say a counterclockwise turn does, which agrees with `0x30` and with the sign of `0x32`. |
| 5.5, `0x9A` command | DLC is given as 5, but the fields add up to 6. |
| 7.4, speed mode example | `01 F6 01 40 02 3A` is described as 600 RPM. 0x140 is 320, as section 6.4 says for the same frame. |
| 5.2, `0x8C` example | `FA 01 FD ...` is a frame of the RS485 version, not a CAN frame. |
