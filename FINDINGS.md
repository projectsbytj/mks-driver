# Findings

Results from the bench, each with its evidence. No bench test has been run yet.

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
| 5.1, `0x39` reply | DLC is given as 4, but an int32 error needs 6. |
| 5.4, `0x94` command | DLC is given as 6, but the fields add up to 8. |
| 5.5, `0x9A` command | DLC is given as 5, but the fields add up to 6. |
| 7.4, speed mode example | `01 F6 01 40 02 3A` is described as 600 RPM. 0x140 is 320, as section 6.4 says for the same frame. |
| 5.2, `0x8C` example | `FA 01 FD ...` is a frame of the RS485 version, not a CAN frame. |
