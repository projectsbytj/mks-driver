# mks-driver

A small, synchronous Python driver for the **MKS SERVO42D** closed-loop stepper over
CAN. Every behaviour it relies on is checked on a bench rig against an external encoder,
because the manual contradicts itself in places.

> **Status: Phase 2 of 7.** Frame encoding is tested, the external encoder rig is checked,
> and the motor answers read requests over CAN. Nothing here can move a motor yet.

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
| `bench/setup_can.sh` | Brings `can0` up for a CANable with slcan firmware (uses sudo) |
| `bench/read_only_check.py` | Reads status and settings from the motor; cannot move it |
| `bench/encoder_reader.py` | Reads the external encoder through the ESP32-S3 |
| `firmware/encoder_esp32s3/` | PlatformIO firmware for that ESP32-S3 |
| `tests/` | Offline tests; no hardware needed |
| `traces/` | Recordings from the bench rig, gzipped |
| `FINDINGS.md` | Bench results and errors found in the manual |

## Install

```bash
python3 -m venv .venv
.venv/bin/pip install -e ".[dev]"
.venv/bin/pytest
```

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
