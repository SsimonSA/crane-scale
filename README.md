# Crane scale

Battery-powered Bluetooth crane scale: 300 kg S-beam load cell, HX711, FireBeetle 2 ESP32-E. Firmware is a PlatformIO project (`src/`); the phone page is `docs/index.html` (Web Bluetooth, Chrome on Android, must be served over HTTPS).

Build and flash: `pio run -t upload` (board on COM3).

## Bluetooth interface

Device name: `CraneScale`. Definitions live in `src/ble_uuids.h`; the phone page repeats them.

| Characteristic | UUID | Properties | Format |
|---|---|---|---|
| Service | `c5a10001-7d3b-4c0e-9f5a-1b2e3d4c5f60` | | |
| Weight | `c5a10002-7d3b-4c0e-9f5a-1b2e3d4c5f60` | read, notify (about 11 Hz) | float32 little-endian, kg, tare applied |
| Peak | `c5a10003-7d3b-4c0e-9f5a-1b2e3d4c5f60` | read, notify | float32 little-endian, kg |
| Command | `c5a10004-7d3b-4c0e-9f5a-1b2e3d4c5f60` | write | opcode byte, optional float32 |
| Status | `c5a10005-7d3b-4c0e-9f5a-1b2e3d4c5f60` | read, notify | uint8 bit flags |

Standard Battery Service (`0x180F`), Battery Level (`0x2A19`), percent.

### Commands

| Opcode | Action |
|---|---|
| `01` | Tare (also resets peak) |
| `02` | Reset peak |
| `03` | Calibrate zero: empty hook |
| `04` + float32 LE kg | Calibrate span with a known weight on the hook |
| `05` | Sleep |

### Status flags

| Bit | Meaning |
|---|---|
| `0x01` | Stable |
| `0x02` | Overload (gross load above 300 kg) |
| `0x04` | Battery low |
| `0x08` | Calibrated (zero and span stored) |

## Serial commands

115200 baud, newline-terminated: `z` capture zero, `c <kg>` capture span, `t` tare, `r` reset peak, `p` print calibration, `b` battery now and the last sleep record, `a <seconds>` set the auto-sleep timeout until reboot (test aid; default 30 minutes), `v <mV>` override the low-battery cutoff, with the warning 150 mV above it (test aid; survives deep sleep, cleared by a reset or `v 0`; real cutoff 3400 mV).
