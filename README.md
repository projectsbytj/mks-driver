# mks-driver

A small, synchronous Python driver for the **MKS SERVO42D** closed-loop stepper over
CAN. Every behaviour it relies on is checked on a bench rig against an external encoder,
because the manual contradicts itself in places.

> **Status: v0.1.0.** The core commands, homing with a limit switch, extra reads and
> settings work on one SERVO42D (firmware V1.0.6), and the motor's reply behaviour is
> measured (see `FINDINGS.md`). Three settings commands are built from the manual and
> were never sent to the motor: `0x82`, `0x83` and `0x94`.
>
> **Read the top of `FINDINGS.md` before relying on this motor:** its "complete" status
> does not prove it reached the target.

## Design

- **Synchronous API** with one background reader thread. No asyncio.
- **Raw units only**: encoder counts (16384 per motor revolution), speed 0-3000, acc 0-255.
- **No hidden behaviour**: no caching, automatic retries or silent fallbacks.
- **Loud errors**: a failure raises an exception where it happens.
- **One clock**: CAN frames and encoder samples are both stamped with `time.monotonic_ns()`.

## Layout

| Path | Contents |
|---|---|
| `mks_driver/frame.py` | Checksum, integer packing, building and parsing frames |
| `mks_driver/bus.py` | CAN interface, reader thread, reply queues, frame log |
| `mks_driver/motor.py` | `Motor`: one method per command |
| `mks_driver/units.py` | Optional conversions (counts, degrees, RPM) |
| `bench/setup_can.sh` | Brings `can0` up for a CANable with slcan firmware (uses sudo) |
| `bench/read_only_check.py` | Reads status and settings from the motor; cannot move it |
| `bench/session.py`, `bench/safety.py` | Shared bench setup: limits, logging, emergency stop |
| `bench/check_*.py` | One pass/fail check per command, against the external encoder |
| `bench/q*.py` | One experiment per bench question; results are in `FINDINGS.md` |
| `bench/encoder_reader.py` | Reads the external encoder through the ESP32-S3 |
| `firmware/encoder_esp32s3/` | PlatformIO firmware for that ESP32-S3 |
| `tests/` | Offline tests; no hardware needed |
| `traces/` | Recordings from the bench rig, gzipped (about 50 MB) |
| `FINDINGS.md` | Bench results and errors found in the manual |

## Install

```bash
python3 -m venv .venv
.venv/bin/pip install -e ".[dev]"
.venv/bin/pytest
```

## Quick start

```python
from mks_driver.bus import Bus
from mks_driver.motor import Motor, MOVE_ABS_AXIS

with Bus("can0", log_path="run.can.csv") as bus:       # every frame is logged here
    motor = Motor(bus, can_id=1)
    start = motor.read_encoder()                       # counts, 16384 per revolution
    motor.enable(True)
    status = motor.move_abs(speed=60, acc=10, target=start + 4096)   # 1 = starting
    status = motor.wait_done(MOVE_ABS_AXIS, timeout_s=10)            # 2 = complete
```

The motor must be in SR_vFOC mode with CanRSP enabled. This example has no limits or
emergency stop; the scripts in `bench/` add both.

## Motor API: `mks_driver.motor`

Units are raw: position in encoder counts, speed 0-3000, acc 0-255. **A larger acc is a
harsher ramp, and acc 0 means no ramp at all.** Even with a ramp, the motor jumps to
about 25 RPM first.

| Method | Command | Returns |
|---|---|---|
| `read_encoder()` | `0x31` | Position in counts. Positive is counterclockwise, facing the shaft end. |
| `query_status()` | `0xF1` | 1 stopped, 2 speeding up, 3 slowing down, 4 full speed, 5 homing, 6 calibrating |
| `read_io()` | `0x34` | IO byte; bit 0 is IN_1, the limit switch input |
| `read_speed()` | `0x32` | RPM, signed like the encoder. A one-second average, 1-2 s behind. |
| `read_angle_error()` | `0x39` | Commanded minus real angle, in 1/51200 of a revolution |
| `read_protection()` | `0x3E` | True if stall protection has tripped |
| `release_protection()` | `0x3D` | Nothing. Raises if nothing was tripped. |
| `read_setting(code)` | `0x00` | A stored setting as raw bytes, laid out like the command that sets it |
| `set_working_current(mA)` | `0x83` | Nothing. **Writes flash.** |
| `set_respond(respond, active)` | `0x8C` | Nothing. **Writes flash.** |
| `set_work_mode(mode)` | `0x82` | Nothing. **Writes flash.** |
| `set_protection(on)` | `0x88` | Nothing. Stall protection on or off. **Writes flash.** |
| `set_home_params(trig_high, dir_ccw, speed, end_limit)` | `0x90` | Nothing. **Writes flash.** |
| `set_nolimit_home_params(return_counts, mA)` | `0x94` | Nothing. **Writes flash.** Never sent to the real motor. |
| `go_home()` | `0x91` | Immediate status, 1 = started. Runs until the switch; see Homing below. |
| `set_zero()` | `0x92` | Nothing. The current position becomes 0; the motor does not move. |
| `enable(on)` | `0xF3` | Nothing |
| `move_abs(speed, acc, target, replace=False)` | `0xF5` | Immediate status, 1 = starting |
| `stop_move_abs(acc)` | `0xF5` | Immediate status. acc 0 stops at once. |
| `run_speed(dir_bit, speed, acc, replace=False)` | `0xF6` | Immediate status. dir_bit 1 counts up. Runs until stopped. |
| `stop_speed(acc)` | `0xF6` | Immediate status |
| `emergency_stop()` | `0xF7` | Nothing. The motor stays enabled. Raises if the motor was already at rest. After a stream, send it three times (see `FINDINGS.md`). |
| `wait_done(cmd, timeout_s)` | | Status of the next reply to `cmd`: 2 complete, 3 end limit |
| `send_raw(cmd, payload)` | any | The first reply as a `Frame`, unchecked |

Errors:

- `MotorError`: the motor replied with status 0, or with an unexpected length.
- `ReplyTimeout`: no reply arrived. After `wait_done()` the motor may still be moving.
- `BusError`: the reader thread stopped, for example on a frame with a bad checksum.
  `Bus(..., drop_bad_checksums=True)` drops and counts such frames instead
  (`bad_checksum_count`, `last_bad_frame`); the waiting call then gets a `ReplyTimeout`.
- `ValueError` / `OverflowError`: a value is outside the protocol's range. Nothing is sent.

A move replies twice: status 1 at once, and status 2 when the motion ends. By default a
move refuses to send while an earlier reply to the same command is unread, because
replies can only be matched by command code. `emergency_stop()` is never refused.

To replace a running move, or to stream targets, pass `replace=True`:

```python
for target in targets:                                   # 50-100 Hz, no faster
    motor.move_abs(speed, acc, target, replace=True)     # returns after status 1
motor.wait_done(MOVE_ABS_AXIS, timeout_s=5)              # status 2 of the last one
time.sleep(0.5)                                          # a kept command would start now
assert motor.query_status() == 1                         # at rest
assert abs(motor.read_encoder() - targets[-1]) < 20      # status 2 alone is not proof
```

`replace=True` first discards unread completions of earlier moves (the motor sends one
whenever it briefly catches up), and raises if one of them reports a failure. The stop
methods always work this way.

## Homing

```python
motor.set_home_params(trig_high=True, dir_ccw=True, speed=10, end_limit=False)  # once; writes flash
motor.go_home()                                    # status 1: started
motor.wait_done(mks.GO_HOME, timeout_s=12.0)       # status 2: homed, encoder now reads 0
```

Homing has no target: only the switch ends it. Measured on the bench, in order of
importance (details in `FINDINGS.md`):

1. **Watch it from the host.** Poll `read_encoder()` while it runs and stop it if it
   turns the wrong way or travels too far. `bench/h2_home.py` does this.
2. **The direction bit is the reverse of the manual.** `dir_ccw=True` homes towards
   negative counts. Find the right value with a watchdog, not from the manual.
3. **If the switch is already pressed, the motor first backs off 180 degrees.** Do not
   send an emergency stop during that back-off: the motor then needs a power cycle.
4. **Status 2 can be missing** (2 runs of 44). `query_status()` reads 5 while homing
   runs and 1 when it is over.
5. **Leave `end_limit` off** and limit the range in your own code. With it on, the
   shaft is released after homing and later moves did not behave consistently.

The home position repeated within 0.6 degrees over 44 runs.

## Safety notes

The motor does several things the manual does not mention. Each was measured on the
bench; the evidence is in `FINDINGS.md`.

1. **Check the position after every move.** Status 2 ("complete") does not prove the
   motor is at its target. Read `read_encoder()` and compare.
2. **Stream targets at 100 Hz or below.** Faster streams can make the motor run an old
   command again by itself when its motion ends (2 of 10 streams at 200 Hz, 64 of 80 at
   500 Hz, 0 of 24 at 50 and 100 Hz).
3. **After streaming, send an emergency stop three times, 50 ms apart.** A single stop
   can be followed by that old command.
4. **`emergency_stop()` raises on a motor at rest.** The motor answers status 0 then.
5. **Never emergency-stop a homing run that started on the pressed switch.** The motor
   then needs a power cycle. See Homing above.
6. **Speed mode runs until stopped.** `run_speed()` has no time limit of its own; the
   caller must stop it.
7. **Methods marked "Writes flash" change the motor for every program** and survive a
   power cycle.
8. **Never place a joint by "release, turn by hand, enable".** After that, absolute moves
   run off in the direction of the hand turn. Home the motor or power-cycle it first.
9. **Stall protection releases the shaft by itself** after about a second of being
   blocked. The only signs are status 0 on the next move (`MotorError`) and
   `read_protection()`. On an arm, the joint is then free.
10. **Below about 5 RPM the shaft moves one full step (1.8 degrees) at a time.** Gear the
    motor so that it runs faster if slow motion must be smooth.

The limits in `bench/safety.py` protect the bench rig only. The driver itself accepts
the motor's full range.

## Bench checks

```bash
./bench/setup_can.sh                         # once after plugging in the CANable (sudo)
.venv/bin/python -m bench.check_reads        # no motion
.venv/bin/python -m bench.check_move_abs     # moves 90 degrees and back
```

Each script prints what it measured and `PASS` or `FAIL`, and records its logs under
`traces/`. All motion goes through `bench/safety.py`: speed up to 300, acc 1-100, and
within 2 revolutions of the start. Any error or Ctrl+C sends an emergency stop.

A script that needs more passes its own `safety.Limits` to `bench_session()`, which
prints them when the run starts. `q4b_high_speed` does (speed up to 3000), and the
homing scripts (`h1_jog` to `h4_end_limit`) use narrower limits with an absolute range,
for a rig with only 270 degrees of travel.

### Configuring a motor

```bash
.venv/bin/python -m bench.configure_motor --read-only   # show the stored settings
.venv/bin/python -m bench.configure_motor               # offer each change
```

The standard configuration is SR_vFOC mode, 2000 mA and CanRSP respond + active. The
script shows every stored setting, asks before each write to the motor's flash, reads
the value back, and prints a before/after comparison. It never changes the CAN ID or
bitrate.

## Frames: `mks_driver.frame`

Every command and reply is one CAN frame. The CAN ID is the motor's address, and the data
is `[command][payload][checksum]`. The checksum is the CAN ID plus all bytes before it,
keeping the low 8 bits. Integers are big-endian.

**1. Build a command.** This is the manual's example for `0xF5`, "move to an absolute
position": 600 RPM, acc 2, target 0x4000 counts (one revolution).

```python
from mks_driver import frame

payload = frame.pack_uint(600, 2) + bytes([2]) + frame.pack_int24(0x4000)
data = frame.build_frame(can_id=1, cmd=0xF5, payload=payload)
print(data.hex(" "))   # f5 02 58 02 00 40 00 92
```

**2. Parse a reply.** The checksum is verified first; a bad one raises `ChecksumError`.

```python
reply = frame.parse_frame(1, bytes.fromhex("F5 01 F7"))
print(hex(reply.cmd), reply.payload[0])   # 0xf5 1   (1 = move started)
```

**3. Decode a number.** An encoder reading (`0x31`) is a signed 48-bit integer.

```python
print(frame.unpack_int48(bytes.fromhex("FF FF FF FF C0 00")))   # -16384
```

| Function | Purpose |
|---|---|
| `build_frame(can_id, cmd, payload=b"")` | Data bytes of a command, checksum included |
| `parse_frame(can_id, data)` | Verified `Frame(can_id, cmd, payload)` |
| `checksum(can_id, body)` | The MKS checksum on its own |
| `pack_int24` / `unpack_int24` | Signed move target |
| `pack_int48` / `unpack_int48` | Signed encoder value |
| `pack_int`, `pack_uint`, `unpack_int`, `unpack_uint` | Any other width, in bytes |

A value that does not fit raises `OverflowError`. Impossible frames raise `FrameError`.

## External encoder

A 600 PPR quadrature encoder (2400 counts/rev) is coupled to the motor shaft and counted
by an ESP32-S3: A on GPIO 4, B on GPIO 5, each with a 4.7 kΩ pull-up to 3.3 V.

The encoder needs 5 V. On some ESP32-S3 boards the `5Vin` pin is an input only, and gives
no 5 V until the board's `IN-OUT` solder pad is bridged. An unpowered encoder looks like
this: the stream runs normally, but the count stays at exactly 0 while the shaft turns.

```bash
cd firmware/encoder_esp32s3
../../.venv/bin/pio run -e uart -t upload    # -e usb for the board's native USB port
cd ../..
.venv/bin/python -m bench.encoder_reader --port /dev/ttyACM0 --seconds 5 --zero
```

The port number can change when devices are replugged, and a CANable with slcan firmware
is also a `/dev/ttyACM*` device. Check which is which with `udevadm info /dev/ttyACM0`.

In a script:

```python
from bench.encoder_reader import EncoderReader

with EncoderReader("/dev/ttyACM0", csv_path="traces/run.csv") as encoder:
    encoder.zero()
    print(encoder.latest().count)   # raises if the newest sample is over 0.1 s old
    print(encoder.info())           # firmware diagnostics: dropped, resyncs...
```

Each CSV row is `host_ns,esp_us,count`. Use `host_ns` to line samples up with CAN frames,
and `esp_us` for speed and acceleration, because its spacing has no USB jitter.

## License

MIT. See `LICENSE`.
