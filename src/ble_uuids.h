// BLE identifiers and wire formats. Shared with the phone page (see README.md).
#pragma once

#define BLE_DEVICE_NAME "CraneScale"

#define UUID_SCALE_SERVICE "c5a10001-7d3b-4c0e-9f5a-1b2e3d4c5f60"
#define UUID_WEIGHT        "c5a10002-7d3b-4c0e-9f5a-1b2e3d4c5f60"  // notify/read, float32 LE, kg
#define UUID_PEAK          "c5a10003-7d3b-4c0e-9f5a-1b2e3d4c5f60"  // notify/read, float32 LE, kg
#define UUID_COMMAND       "c5a10004-7d3b-4c0e-9f5a-1b2e3d4c5f60"  // write, opcode [+ float32 LE]
#define UUID_STATUS        "c5a10005-7d3b-4c0e-9f5a-1b2e3d4c5f60"  // notify/read, uint8 flags

// Command opcodes (first byte written to UUID_COMMAND).
#define CMD_TARE       0x01
#define CMD_RESET_PEAK 0x02
#define CMD_CAL_ZERO   0x03
#define CMD_CAL_SPAN   0x04  // followed by float32 LE: known weight in kg
#define CMD_SLEEP      0x05

// Status flags.
#define STATUS_STABLE      0x01
#define STATUS_OVERLOAD    0x02
#define STATUS_LOW_BATTERY 0x04
#define STATUS_CALIBRATED  0x08
