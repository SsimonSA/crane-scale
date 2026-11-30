// Milestone 8: sleep and wake, on top of BLE. Weight, peak and status notify; commands accepted over BLE
// and over serial.
//
// Serial commands (115200, newline-terminated):
//   z          capture zero (nothing on the hook except rigging), store in NVS
//   c <kg>     capture span with a known weight of <kg> on the hook, store in NVS
//   t          tare (same as a short button press)
//   r          reset peak
//   p          print stored calibration
//
// Off is deep sleep: hold the button 2 s and release, or CMD_SLEEP, or the
// low-battery cutoff. A button press wakes it.
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>
#include <sys/time.h>
#include "ble_uuids.h"
#include "config.h"
#include "hx711.h"

static Hx711 hx;
static Preferences prefs;

// Calibration (NVS) and tare (RAM), all in raw counts.
static float zeroOffset = 0;
static float countsPerKg = DEFAULT_COUNTS_PER_KG;
static bool calibrated = false;
static float tareCounts = 0;

static float peakKg = 0;
static bool peakDirty = true;
static uint8_t statusFlags = 0;
static uint32_t batteryMv = 0;

enum Capture { CAP_NONE, CAP_TARE, CAP_ZERO, CAP_SPAN };
static Capture capture = CAP_NONE;
static int capTotal = 0, capLeft = 0;
static double capSum = 0;
static float capKg = 0;

// BLE
static NimBLEServer *bleServer = nullptr;
static NimBLECharacteristic *chrWeight, *chrPeak, *chrStatus, *chrBattery;
// A command written over BLE arrives on the NimBLE task; hand it to loop().
static volatile uint8_t pendingOp = 0;
static volatile float pendingKg = 0;

// Auto-sleep bookkeeping.
static uint32_t autoSleepMs = AUTO_SLEEP_MS;  // `a <seconds>` overrides until reboot
static uint32_t lastActivityMs = 0;
static float activityRefKg = 0;
static volatile bool bleActivity = false;     // set on the NimBLE task
static void touchActivity() { lastActivityMs = millis(); }

static bool longHeld = false;     // button held past the long-press time
static bool swallowPress = false;  // button was down at boot: ignore that press

static bool bleConnected() { return bleServer && bleServer->getConnectedCount() > 0; }

// ---------------------------------------------------------------- battery

static uint32_t readBatteryMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(PIN_VBAT);
  return (uint32_t)((sum / 16) * VBAT_DIVIDER);
}

static uint8_t batteryPercent() {
  if (batteryMv <= VBAT_CUTOFF_MV) return 0;
  if (batteryMv >= VBAT_FULL_MV) return 100;
  return (uint8_t)((batteryMv - VBAT_CUTOFF_MV) * 100 / (VBAT_FULL_MV - VBAT_CUTOFF_MV));
}

// Sleep record: battery voltage going into sleep is kept in RTC memory (which
// survives deep sleep), compared with the voltage at wake, and the pair is
// stored in NVS so the `b` command can show it later.
enum SleepReason : uint8_t { SLEEP_NONE, SLEEP_BUTTON, SLEEP_PHONE, SLEEP_IDLE, SLEEP_LOW_BATTERY };
static const char *const SLEEP_REASON_NAME[] = {"none", "button", "phone", "idle", "low battery"};
RTC_DATA_ATTR static uint32_t rtcSleepMv = 0;
RTC_DATA_ATTR static int64_t rtcSleepAtUs = 0;
RTC_DATA_ATTR static uint8_t rtcSleepReason = SLEEP_NONE;

static int64_t rtcNowUs() {  // keeps counting through deep sleep
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  return (int64_t)tv.tv_sec * 1000000LL + tv.tv_usec;
}

static void printSleepRecord() {
  prefs.begin("sleep", true);
  if (!prefs.isKey("before")) {
    Serial.println("sleep record: none yet");
  } else {
    uint32_t before = prefs.getUInt("before", 0), after = prefs.getUInt("after", 0);
    Serial.printf("sleep record: %lu min asleep (%s), battery %lu mV before, %lu mV after, change %ld mV\n",
                  (unsigned long)prefs.getUInt("minutes", 0), SLEEP_REASON_NAME[prefs.getUChar("why", 0)],
                  (unsigned long)before, (unsigned long)after, (long)after - (long)before);
  }
  prefs.end();
}

// Call at boot, after the first battery reading.
static void recordWake() {
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0 && rtcSleepReason != SLEEP_NONE) {
    prefs.begin("sleep", false);
    prefs.putUInt("before", rtcSleepMv);
    prefs.putUInt("after", batteryMv);
    prefs.putUInt("minutes", (uint32_t)((rtcNowUs() - rtcSleepAtUs) / 60000000LL));
    prefs.putUChar("why", rtcSleepReason);
    prefs.end();
  }
  rtcSleepReason = SLEEP_NONE;
  printSleepRecord();
}

static void sleepNow(SleepReason why) {
  Serial.printf("going to deep sleep (%s); press the button to wake\n", SLEEP_REASON_NAME[why]);
  Serial.flush();
  if (bleServer) NimBLEDevice::deinit(true);  // drops any connection, radio off
  delay(50);
  rtcSleepMv = readBatteryMv();               // radio off, same conditions as the wake reading
  rtcSleepAtUs = rtcNowUs();
  rtcSleepReason = why;
  Serial.printf("battery going into sleep: %lu mV\n", (unsigned long)rtcSleepMv);
  Serial.flush();
  digitalWrite(PIN_LED, LOW);
  hx.powerDown();                       // SCK high: HX711 and bridge excitation off
  rtc_gpio_hold_en((gpio_num_t)PIN_HX_SCK);
  rtc_gpio_pullup_en((gpio_num_t)PIN_BUTTON);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_BUTTON);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_BUTTON, 0);
  esp_deep_sleep_start();
}

// Test aid: `v <mV>` replaces the cutoff threshold (and puts the low-battery
// warning 150 mV above it). Kept in RTC memory so it also applies to the boot
// check after a button wake; a reset or power cycle clears it.
RTC_DATA_ATTR static uint32_t rtcCutoffOverrideMv = 0;
static uint32_t cutoffMv() { return rtcCutoffOverrideMv ? rtcCutoffOverrideMv : VBAT_CUTOFF_MV; }
static uint32_t lowMv() { return rtcCutoffOverrideMv ? rtcCutoffOverrideMv + 150 : VBAT_LOW_MV; }

static void checkBattery() {
  batteryMv = readBatteryMv();
  if (batteryMv < cutoffMv()) {
    Serial.printf("battery %lu mV below cutoff %lu mV, sleeping\n", (unsigned long)batteryMv,
                  (unsigned long)cutoffMv());
    sleepNow(SLEEP_LOW_BATTERY);
  }
  if (chrBattery) {
    uint8_t pct = batteryPercent();
    chrBattery->setValue(&pct, 1);
    if (bleConnected()) chrBattery->notify();
  }
}

// ------------------------------------------------------------ calibration

static void loadCal() {
  prefs.begin("scale", true);
  calibrated = prefs.isKey("zero") && prefs.isKey("cpk");
  zeroOffset = prefs.getFloat("zero", 0);
  countsPerKg = prefs.getFloat("cpk", DEFAULT_COUNTS_PER_KG);
  prefs.end();
}

static void saveCal(bool spanDone) {
  prefs.begin("scale", false);
  prefs.putFloat("zero", zeroOffset);
  if (spanDone) prefs.putFloat("cpk", countsPerKg);
  calibrated = prefs.isKey("zero") && prefs.isKey("cpk");
  prefs.end();
}

static void printCal() {
  Serial.printf("cal: zero=%.0f counts_per_kg=%.2f %s\n", zeroOffset, countsPerKg,
                calibrated ? "(stored)" : "(span NOT calibrated, using default)");
}

static void resetPeak() {
  peakKg = 0;
  peakDirty = true;
}

static void startCapture(Capture what, int samples, float kg = 0) {
  if (capture != CAP_NONE) {
    Serial.println("busy");
    return;
  }
  capture = what;
  capTotal = capLeft = samples;
  capSum = 0;
  capKg = kg;
}

static void finishCapture(float mean) {
  switch (capture) {
    case CAP_TARE:
      tareCounts = mean - zeroOffset;
      resetPeak();
      Serial.printf("tare done: %.3f kg removed\n", tareCounts / countsPerKg);
      break;
    case CAP_ZERO:
      zeroOffset = mean;
      tareCounts = 0;
      resetPeak();
      saveCal(false);
      Serial.printf("zero captured: %.0f counts\n", zeroOffset);
      break;
    case CAP_SPAN: {
      float delta = mean - zeroOffset;
      if (fabsf(delta) < MIN_CAL_DELTA_COUNTS) {
        Serial.printf("span REJECTED: only %.0f counts above zero\n", delta);
      } else {
        countsPerKg = delta / capKg;
        tareCounts = 0;
        resetPeak();
        saveCal(true);
        Serial.printf("span captured: %.0f counts for %.3f kg\n", delta, capKg);
        printCal();
      }
      break;
    }
    default:
      break;
  }
  capture = CAP_NONE;
}

static void runCommand(uint8_t op, float kg) {
  touchActivity();
  switch (op) {
    case CMD_TARE:
      startCapture(CAP_TARE, TARE_SAMPLES);
      break;
    case CMD_RESET_PEAK:
      resetPeak();
      Serial.println("peak reset");
      break;
    case CMD_CAL_ZERO:
      Serial.println("capturing zero...");
      startCapture(CAP_ZERO, CAL_SAMPLES);
      break;
    case CMD_CAL_SPAN:
      if (!(kg > 0)) {
        Serial.println("span needs a weight above 0 kg");
      } else {
        Serial.printf("capturing span for %.3f kg...\n", kg);
        startCapture(CAP_SPAN, CAL_SAMPLES, kg);
      }
      break;
    case CMD_SLEEP:
      sleepNow(SLEEP_PHONE);
      break;
    default:
      Serial.printf("unknown command 0x%02x\n", op);
  }
}

// ------------------------------------------------------------------- BLE

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *) override {
    bleActivity = true;
    Serial.println("BLE: connected");
  }
  void onDisconnect(NimBLEServer *) override {
    Serial.println("BLE: disconnected");
    NimBLEDevice::startAdvertising();
  }
};

class CommandCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *chr) override {
    std::string v = chr->getValue();
    if (v.empty()) return;
    float kg = 0;
    if (v.size() >= 5) memcpy(&kg, v.data() + 1, 4);
    pendingKg = kg;
    pendingOp = (uint8_t)v[0];
  }
};

static void setupBle() {
  NimBLEDevice::init(BLE_DEVICE_NAME);
  bleServer = NimBLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());

  NimBLEService *svc = bleServer->createService(UUID_SCALE_SERVICE);
  chrWeight = svc->createCharacteristic(UUID_WEIGHT, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  chrPeak = svc->createCharacteristic(UUID_PEAK, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  chrStatus = svc->createCharacteristic(UUID_STATUS, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *chrCommand =
      svc->createCharacteristic(UUID_COMMAND, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  chrCommand->setCallbacks(new CommandCallbacks());
  svc->start();

  NimBLEService *bat = bleServer->createService("180F");
  chrBattery = bat->createCharacteristic("2A19", NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  uint8_t pct = batteryPercent();
  chrBattery->setValue(&pct, 1);
  bat->start();

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(UUID_SCALE_SERVICE);
  adv->setScanResponse(true);  // the name goes in the scan response
  adv->start();
}

// ------------------------------------------------------------------ inputs

static void handleSerialLine(char *line) {
  switch (line[0]) {
    case 'z': runCommand(CMD_CAL_ZERO, 0); break;
    case 'c': runCommand(CMD_CAL_SPAN, atof(line + 1)); break;
    case 't': runCommand(CMD_TARE, 0); break;
    case 'r': runCommand(CMD_RESET_PEAK, 0); break;
    case 'p': printCal(); break;
    case 'b':
      Serial.printf("battery now %lu mV\n", (unsigned long)readBatteryMv());
      printSleepRecord();
      break;
    case 'a': {  // test aid: auto-sleep timeout in seconds, until reboot
      long s = atol(line + 1);
      if (s > 0) autoSleepMs = (uint32_t)s * 1000UL;
      touchActivity();
      Serial.printf("auto-sleep after %lu s idle\n", (unsigned long)(autoSleepMs / 1000));
      break;
    }
    case 'v': {  // test aid: cutoff threshold in mV, 0 restores the real one
      rtcCutoffOverrideMv = (uint32_t)atol(line + 1);
      Serial.printf("cutoff %lu mV, low warning %lu mV%s\n", (unsigned long)cutoffMv(), (unsigned long)lowMv(),
                    rtcCutoffOverrideMv ? " (TEST OVERRIDE, cleared by reset)" : "");
      checkBattery();
      break;
    }
    default: Serial.println("commands: z | c <kg> | t | r | p | b | a <s> | v <mV>");
  }
}

static void pollSerial() {
  static char buf[32];
  static size_t len = 0;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len) {
        buf[len] = 0;
        handleSerialLine(buf);
        len = 0;
      }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }
}

// Short press: tare. Held for LONG_PRESS_MS: the LED flickers to show the hold
// has registered, and the unit sleeps when the button is released (sleeping
// while it is still held would wake it straight away).
static void pollButton(uint32_t now) {
  static bool rawLast = true, stable = true;
  static uint32_t rawChangedAt = 0, pressedAt = 0;
  bool raw = digitalRead(PIN_BUTTON);
  if (raw != rawLast) {
    rawLast = raw;
    rawChangedAt = now;
  }
  if (raw != stable && now - rawChangedAt >= DEBOUNCE_MS) {
    stable = raw;
    touchActivity();
    if (!stable) {
      pressedAt = now;
    } else if (swallowPress) {
      swallowPress = false;  // this was the press that woke us
    } else if (longHeld) {
      Serial.println("button: long press -> sleep");
      sleepNow(SLEEP_BUTTON);
    } else {
      Serial.println("button: short press -> tare");
      runCommand(CMD_TARE, 0);
    }
  }
  longHeld = !stable && !swallowPress && now - pressedAt >= LONG_PRESS_MS;
}

// ------------------------------------------------------------------- scale

static int32_t median3(int32_t a, int32_t b, int32_t c) {
  if (a > b) std::swap(a, b);
  if (b > c) std::swap(b, c);
  return a > b ? a : b;
}

// Called once per block of BLOCK_SAMPLES raw samples, about 11 times a second.
static void publish(float raw) {
  static float window[STABLE_BLOCKS];
  static int wi = 0, wn = 0, blocks = 0;

  float kg = (raw - zeroOffset - tareCounts) / countsPerKg;
  float grossKg = (raw - zeroOffset) / countsPerKg;

  if (fabsf(grossKg - activityRefKg) > AUTO_SLEEP_DELTA_KG) {
    activityRefKg = grossKg;
    touchActivity();
  }

  window[wi] = kg;
  wi = (wi + 1) % STABLE_BLOCKS;
  if (wn < STABLE_BLOCKS) wn++;
  float lo = window[0], hi = window[0];
  for (int i = 1; i < wn; i++) {
    lo = min(lo, window[i]);
    hi = max(hi, window[i]);
  }

  uint8_t flags = 0;
  if (wn == STABLE_BLOCKS && hi - lo < STABLE_RANGE_KG) flags |= STATUS_STABLE;
  if (fabsf(grossKg) > OVERLOAD_KG) flags |= STATUS_OVERLOAD;
  if (batteryMv < lowMv()) flags |= STATUS_LOW_BATTERY;
  if (calibrated) flags |= STATUS_CALIBRATED;

  bool connected = bleConnected();
  chrWeight->setValue(kg);
  if (connected) chrWeight->notify();
  if (flags != statusFlags || peakDirty) {
    statusFlags = flags;
    chrStatus->setValue(&statusFlags, 1);
    chrPeak->setValue(peakKg);
    if (connected) {
      chrStatus->notify();
      chrPeak->notify();
    }
    peakDirty = false;
  }

  if (++blocks >= 5) {  // serial log about twice a second
    blocks = 0;
    Serial.printf("kg=%.3f peak=%.3f raw=%.0f st=%02x bat=%lu%s\n", kg, peakKg, raw, statusFlags,
                  (unsigned long)batteryMv, connected ? " ble" : "");
  }
}

static void pollScale() {
  static int blockN = 0;
  static double blockSum = 0;
  static int32_t h1 = 0, h2 = 0;
  static int seen = 0;
  if (!hx.ready()) return;
  int32_t v = hx.read();

  if (capture != CAP_NONE) {
    capSum += v;
    if (--capLeft == 0) finishCapture((float)(capSum / capTotal));
  }

  // Peak from the raw stream, through a median of 3 to reject single glitches.
  if (seen >= 2 && capture == CAP_NONE) {
    float kg = (median3(v, h1, h2) - zeroOffset - tareCounts) / countsPerKg;
    if (kg > peakKg) {
      peakKg = kg;
      peakDirty = true;
    }
  }
  h2 = h1;
  h1 = v;
  if (seen < 2) seen++;

  blockSum += v;
  if (++blockN == BLOCK_SAMPLES) {
    publish((float)(blockSum / BLOCK_SAMPLES));
    blockN = 0;
    blockSum = 0;
  }
}

// --------------------------------------------------------------------- LED

static bool ledPattern(uint32_t now) {
  if (longHeld) return (now % 100) < 50;                            // flicker: release to sleep
  if (capture != CAP_NONE) return (now % 100) < 50;                 // flicker: capturing
  if (statusFlags & STATUS_LOW_BATTERY) {                           // triple blink every 3 s
    uint32_t t = now % 3000;
    return t < 600 && (t % 200) < 100;
  }
  if (bleConnected()) return (now % 3000) >= 150;                   // on, brief wink
  return (now % 1000) < 150;                                        // advertising: slow blink
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);

  // Undo anything left latched by a previous deep sleep.
  rtc_gpio_hold_dis((gpio_num_t)PIN_HX_SCK);
  rtc_gpio_deinit((gpio_num_t)PIN_BUTTON);

  hx.begin(PIN_HX_DOUT, PIN_HX_SCK);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  delay(5);
  swallowPress = digitalRead(PIN_BUTTON) == LOW;

  Serial.println();
  Serial.printf("CraneScale M9: low-battery cutoff (%s)\n",
                esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0 ? "woken by button" : "cold start");
  checkBattery();  // before the radio starts; sleeps straight away on a flat cell
  Serial.printf("battery %lu mV\n", (unsigned long)batteryMv);
  recordWake();
  loadCal();
  printCal();
  setupBle();
  Serial.println("BLE: advertising as " BLE_DEVICE_NAME);
  if (rtcCutoffOverrideMv) Serial.printf("TEST OVERRIDE: cutoff %lu mV\n", (unsigned long)rtcCutoffOverrideMv);
  Serial.println("commands: z | c <kg> | t | r | p | b | a <s> | v <mV>");
  touchActivity();
}

void loop() {
  static uint32_t lastBattery = 0;
  uint32_t now = millis();

  if (pendingOp) {
    uint8_t op = pendingOp;
    pendingOp = 0;
    Serial.printf("BLE command 0x%02x\n", op);
    runCommand(op, pendingKg);
  }

  pollSerial();
  pollButton(now);
  pollScale();

  if (now - lastBattery >= VBAT_CHECK_MS) {
    lastBattery = now;
    checkBattery();
  }

  if (bleActivity) {
    bleActivity = false;
    touchActivity();
  }
  if (millis() - lastActivityMs >= autoSleepMs) {
    Serial.printf("idle for %lu s -> auto-sleep\n", (unsigned long)(autoSleepMs / 1000));
    sleepNow(SLEEP_IDLE);
  }

  digitalWrite(PIN_LED, ledPattern(now));
}
