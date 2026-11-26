// Pins and constants shared across the firmware.
#pragma once
#include <Arduino.h>

static const int PIN_LED = 4;
static const int PIN_BUTTON = 13;
static const int PIN_HX_DOUT = 25;
static const int PIN_HX_SCK = 26;
static const int PIN_VBAT = 34;

static const uint32_t DEBOUNCE_MS = 30;
static const uint32_t LONG_PRESS_MS = 2000;

// Cell volts per volt at GPIO 34. Measured 2026-11-26: meter 4.145 V, pin 2.1175 V.
static const float VBAT_DIVIDER = 1.958f;
static const uint32_t VBAT_CUTOFF_MV = 3400;   // below this: deep sleep
static const uint32_t VBAT_LOW_MV = 3550;      // below this: low-battery warning
static const uint32_t VBAT_FULL_MV = 4200;
static const uint32_t VBAT_CHECK_MS = 60000;

static const int BLOCK_SAMPLES = 8;       // raw samples averaged per published reading
static const int TARE_SAMPLES = 45;       // about 0.5 s at 90 SPS
static const int CAL_SAMPLES = 180;       // about 2 s at 90 SPS

// Used until a calibration is stored. From the 1.990 mV/V rating at 300 kg.
static const float DEFAULT_COUNTS_PER_KG = 14245.0f;
static const float MIN_CAL_DELTA_COUNTS = 2000.0f;

// Auto-sleep: no button press, no command, no new BLE connection and no load
// change of more than AUTO_SLEEP_DELTA_KG for this long. An idle BLE
// connection does not keep it awake.
static const uint32_t AUTO_SLEEP_MS = 30UL * 60UL * 1000UL;
static const float AUTO_SLEEP_DELTA_KG = 0.2f;

static const float OVERLOAD_KG = 300.0f;  // on gross load (ignores tare)
static const int STABLE_BLOCKS = 10;      // about 0.9 s of published readings
static const float STABLE_RANGE_KG = 0.05f;
