/*
  Digital Weighing Scale v3 - ESP8266 NodeMCU + HX711 + load cell + 16x2 I2C LCD
  Team T020 - Instrumentation

  Libraries: HX711 by Bogdan Necula (bogde), LiquidCrystal I2C by Frank de Brabander
  Board: NodeMCU 1.0 (ESP-12E Module)    Serial Monitor: 115200 baud

  Wiring:  HX711 DT=D6, SCK=D5, VCC=3V3 | LCD SDA=D2, SCL=D1, VCC=VIN (5 V)
           Zero button: D7 -> button -> GND (internal pull-up)
           Status LED : D4 -> 330 ohm -> LED long leg (+), LED short leg (-) -> GND
                        (if your LED is wired to 3V3 instead, set LED_ACTIVE_HIGH to false)

  LED:  blinking = measuring / WAIT (LCD shows WAIT)   solid ON = STABLE (LCD shows STABLE)
        very fast blink = overload, underload or HX711 fault

  Serial commands: P = ticket   T = zero   C = calibrate   R = precise reading
                   D = debug stream   X = cancel calibration
*/

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>
#include "HX711.h"

// ======================================================================
// PINS
// ======================================================================
#define HX711_DOUT   D6   // GPIO12
#define HX711_SCK    D5   // GPIO14
#define LCD_SDA      D2   // GPIO4
#define LCD_SCL      D1   // GPIO5
#define TARE_BUTTON  D7   // GPIO13, active LOW
#define LED_PIN      D4   // GPIO2 (also the on-board LED, which is wired active LOW)
#define LCD_ADDR     0x27 // if the LCD stays blank try 0x3F

// ======================================================================
// >>> CHANGE THIS ONE LINE TO MATCH YOUR LOAD CELL (5 or 10 kg) <<<
// ======================================================================
const float CAPACITY_KG = 10.0f;

// ======================================================================
// CONSTANTS (all tunable values live here)
// ======================================================================
// --- Load cell ---
const float RATED_CAPACITY_G   = CAPACITY_KG * 1000.0f;
const float OVERLOAD_LIMIT_G   = RATED_CAPACITY_G * 1.02f;  // capacity + 2 %
const float UNDERLOAD_LIMIT_G  = -50.0f;
const float ALARM_CLEAR_G      = 20.0f;      // margin before an alarm clears
// Nominal factor: HX711 gain 128 with a 1 mV/V cell gives ~2.147 million counts at full scale.
// Real cells differ by a few percent, so calibrate once with 'C'.
const float DEFAULT_CAL_FACTOR = 2147483.0f / RATED_CAPACITY_G;
const float CAL_FACTOR_MIN     = 20.0f;      // sanity range for a new calibration
const float CAL_FACTOR_MAX     = 2000.0f;
const float CAL_MIN_MASS_G     = 100.0f;     // smallest accepted calibration mass
const float CAL_GOOD_MASS_FRAC = 0.20f;      // advise a mass of at least 20 % of capacity

// --- Display resolution ---
const float STEP_G             = 10.0f;      // 10 g resolution
const float HYSTERESIS_G       = 6.0f;       // moving display changes after +/-0.6 step
const long  MIN_TICKET_G       = 20;         // no ticket below this

// --- Timing (ms) ---
const uint32_t WARMUP_MS         = 10000;    // thermal warm-up before first zero (was 30 s)
const uint32_t SPLASH_MS         = 2000;
const uint32_t DEBOUNCE_MS       = 50;
const uint32_t SENSOR_TIMEOUT_MS = 2000;     // no HX711 data for this long = fault
const uint32_t ZEROED_MSG_MS     = 1000;
const uint32_t CAL_REMOVE_MS     = 5000;     // time to remove the mass after calibration
const uint32_t CAL_SETTLE_ZERO_MS = 1500;    // ignore samples while the platform settles
const uint32_t CAL_SETTLE_MASS_MS = 3000;    // ignore samples while the mass settles
const uint32_t DISPLAY_PERIOD_MS = 200;
const uint32_t DEBUG_PERIOD_MS   = 250;
const uint32_t LED_BLINK_MS      = 250;      // measuring: toggles 4x per second
const uint32_t LED_FAST_MS       = 80;       // alarm / fault
const uint8_t  TARE_SAMPLES      = 20;       // averaged samples per zero
const uint8_t  CAL_SAMPLES       = 40;       // averaged samples per calibration point

// --- Filters ---
const uint8_t MEDIAN_N           = 5;
const float   EMA_ALPHA_MIN      = 0.05f;    // heavy smoothing when steady
const float   EMA_ALPHA_MAX      = 0.70f;    // fast response on big steps
const float   EMA_FAST_DELTA_G   = 25.0f;    // step size that gives full speed

// --- Stability window (time based, works at 10 or 80 SPS) ---
const int      WIN_BUF           = 128;
const uint32_t WINDOW_MS         = 1700;
const uint32_t MIN_SPAN_MS       = 1500;     // window must cover at least 1.5 s
const int      MIN_SAMPLES       = 8;
const float    MAX_RANGE_G       = STEP_G;   // range <= 1 step
const float    MAX_SLOPE_GPS     = 2.0f;     // |slope| limit in g/s

// --- Creep lock ---
// Was 20 g (2 steps): a locked display could be 20 g wrong. Now 4 g, so any real change of
// about half a step releases the lock, while normal creep (a few g over many minutes) does not.
const float UNLOCK_DELTA_G       = 4.0f;
const float EMPTY_BAND_G         = 5.0f;     // below this the scale counts as empty

// --- Auto-zero tracking (temperature drift) ---
const float    AZT_LIMIT_G       = 5.0f;     // +/-0.5 step
const float    AZT_NUDGE_G       = 0.2f;     // slow correction per update
const float    AZT_DEADBAND_G    = 0.3f;
const float    AZT_MAX_TOTAL_G   = 20.0f;    // cap on cumulative correction
const uint32_t AZT_PERIOD_MS     = 2000;

// --- LED polarity: true = D4 -> resistor -> LED -> GND ---
const bool LED_ACTIVE_HIGH = true;

// --- EEPROM ---
const int      EEPROM_SIZE       = 16;
const uint16_t EEPROM_MAGIC      = 0xA55A;

// ======================================================================
// STATE
// ======================================================================
enum Mode : uint8_t {
  MODE_WARMUP, MODE_TARE, MODE_RUN,
  MODE_CAL_WAIT_EMPTY, MODE_CAL_ZERO, MODE_CAL_WAIT_MASS, MODE_CAL_MEASURE, MODE_CAL_REMOVE
};
enum Alarm : uint8_t { ALARM_NONE, ALARM_OVERLOAD, ALARM_UNDERLOAD };

HX711 scale;
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

Mode  mode       = MODE_WARMUP;
Alarm alarmState = ALARM_NONE;

float calibrationFactor = DEFAULT_CAL_FACTOR;  // counts per gram
bool  isCalibrated      = false;
long  zeroRaw           = 0;                   // raw counts at zero
float aztOffsetG        = 0.0f;                // slow auto-zero correction (grams)

// median filter
float   medianBuf[MEDIAN_N];
uint8_t medianCount = 0, medianIdx = 0;

// adaptive EMA
float emaValue = 0.0f;
bool  emaInit  = false;

// stability window
float    winVal[WIN_BUF];
uint32_t winTime[WIN_BUF];
int      winHead = 0, winCount = 0;

// results
float filtered     = 0.0f;
float lastMean     = 0.0f;
bool  lastMeanOk   = false;
bool  isStable     = false;
bool  isLocked     = false;
float lockedWeight = 0.0f;
long  currentGrams = 0;      // the one number shown on LCD and printed on ticket
bool  autoTicketArmed = true;
bool  debugStream  = false;

// timing / misc
uint32_t warmupStart = 0, lastSampleMs = 0, lastDisplayMs = 0, lastDebugMs = 0;
uint32_t lastAztMs = 0, zeroedMsgStart = 0, calRemoveStart = 0, calSettleUntil = 0;
uint32_t warmSamples = 0;
bool     showZeroed = false, sensorFault = false;
uint32_t ticketNumber = 1001;

// sample collector (used by tare and calibration, non-blocking)
long    accSum = 0, accMin = 0, accMax = 0;
uint8_t accCount = 0;

// calibration
long  calZeroRaw = 0;
float calMassG   = 0.0f;
char  massBuf[12];
uint8_t massLen = 0;

// ======================================================================
// EEPROM: factor stored with magic number + XOR checksum
// ======================================================================
struct __attribute__((packed)) CalRecord {
  uint16_t magic;
  float    factor;
  uint8_t  chk;
};

uint8_t recordChecksum(const CalRecord &r) {
  const uint8_t *p = (const uint8_t *)&r;
  uint8_t c = 0;
  for (size_t i = 0; i < sizeof(CalRecord) - 1; i++) c ^= p[i];
  return c;
}

void saveCalibration(float factor) {
  CalRecord r;
  r.magic = EEPROM_MAGIC;
  r.factor = factor;
  r.chk = recordChecksum(r);
  EEPROM.put(0, r);
  EEPROM.commit();   // required on ESP8266
}

bool loadCalibration(float &factor) {
  CalRecord r;
  EEPROM.get(0, r);
  if (r.magic != EEPROM_MAGIC || r.chk != recordChecksum(r)) return false;
  float f = r.factor;
  if (isnan(f) || f < CAL_FACTOR_MIN || f > CAL_FACTOR_MAX) return false;
  factor = f;
  return true;
}

// ======================================================================
// SIGNAL PROCESSING
// ======================================================================

// Median-of-5: sorts the last 5 samples and returns the middle one, rejecting spikes.
float medianPush(float v) {
  medianBuf[medianIdx] = v;
  medianIdx = (medianIdx + 1) % MEDIAN_N;
  if (medianCount < MEDIAN_N) medianCount++;
  float s[MEDIAN_N];
  for (uint8_t i = 0; i < medianCount; i++) s[i] = medianBuf[i];
  for (uint8_t i = 1; i < medianCount; i++) {
    float key = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > key) { s[j + 1] = s[j]; j--; }
    s[j + 1] = key;
  }
  return s[medianCount / 2];
}

// Adaptive EMA: small change = heavy smoothing, large change = fast follow.
float emaUpdate(float v) {
  if (!emaInit) { emaValue = v; emaInit = true; return emaValue; }
  float d = fabsf(v - emaValue);
  float a = (d >= EMA_FAST_DELTA_G)
              ? EMA_ALPHA_MAX
              : EMA_ALPHA_MIN + (EMA_ALPHA_MAX - EMA_ALPHA_MIN) * (d / EMA_FAST_DELTA_G);
  emaValue += a * (v - emaValue);
  return emaValue;
}

// Window store: keeps the last samples with timestamps (ring buffer).
void windowPush(float v) {
  winVal[winHead] = v;
  winTime[winHead] = millis();
  winHead = (winHead + 1) % WIN_BUF;
  if (winCount < WIN_BUF) winCount++;
}

// Window stats: mean, range (max-min) and least-squares slope (g/s) over the last 1.7 s.
bool windowEvaluate(float &mean, float &range, float &slope) {
  if (winCount < MIN_SAMPLES) return false;
  int newest = (winHead - 1 + WIN_BUF) % WIN_BUF;
  uint32_t tNew = winTime[newest];
  float yRef = winVal[newest];            // subtract a reference to keep float maths accurate
  int n = 0;
  float sumY = 0, sumX = 0, sumXY = 0, sumXX = 0;
  float vmin = 1e9f, vmax = -1e9f;
  uint32_t span = 0;
  for (int k = 0; k < winCount; k++) {
    int idx = (winHead - 1 - k + 2 * WIN_BUF) % WIN_BUF;
    uint32_t age = tNew - winTime[idx];
    if (age > WINDOW_MS) break;
    float y = winVal[idx];
    float x = -(float)age / 1000.0f;      // seconds relative to newest sample
    float dy = y - yRef;
    sumY += dy; sumX += x; sumXY += x * dy; sumXX += x * x;
    if (y < vmin) vmin = y;
    if (y > vmax) vmax = y;
    span = age;
    n++;
  }
  if (n < MIN_SAMPLES || span < MIN_SPAN_MS) return false;
  float denom = n * sumXX - sumX * sumX;
  if (denom <= 0.0f) return false;
  slope = (n * sumXY - sumX * sumY) / denom;
  mean  = yRef + sumY / n;
  range = vmax - vmin;
  return true;
}

// Exact rounding to the nearest 10 g (used when the reading is locked, so no hysteresis error).
long roundStep(float w) {
  if (w < 0.0f) w = 0.0f;
  return lroundf(w / STEP_G) * (long)STEP_G;
}

// Quantiser with hysteresis for a MOVING reading: only changes after +/-0.6 step; never negative.
long quantizeHyst(float w, long last) {
  long nearest = roundStep(w);
  if (nearest == last) return last;
  if (fabsf(w - (float)last) >= HYSTERESIS_G) return nearest;
  return last;
}

// Reset filters and locks (used after zero, sensor recovery, cancelled calibration).
void resetFilters() {
  medianCount = 0; medianIdx = 0;
  emaInit = false;
  winCount = 0; winHead = 0;
  isStable = false; isLocked = false; lastMeanOk = false;
  autoTicketArmed = true;
}

// Alarm latch: sets/clears OVERLOAD / UNDERLOAD with hysteresis, prints once per event.
void updateAlarm(float w) {
  if (alarmState == ALARM_NONE) {
    if (w > OVERLOAD_LIMIT_G) {
      alarmState = ALARM_OVERLOAD;
      Serial.println(F("[ALARM] OVERLOAD - remove load"));
    } else if (w < UNDERLOAD_LIMIT_G) {
      alarmState = ALARM_UNDERLOAD;
      Serial.println(F("[ALARM] UNDERLOAD - press zero"));
    }
  } else if (alarmState == ALARM_OVERLOAD && w < OVERLOAD_LIMIT_G - ALARM_CLEAR_G) {
    alarmState = ALARM_NONE;
    Serial.println(F("[INFO] Overload cleared"));
  } else if (alarmState == ALARM_UNDERLOAD && w > UNDERLOAD_LIMIT_G + ALARM_CLEAR_G) {
    alarmState = ALARM_NONE;
    Serial.println(F("[INFO] Underload cleared"));
  }
}

// ======================================================================
// SAMPLE COLLECTOR (non-blocking averaging; takes one sample per call)
// ======================================================================
void accStart() {
  accSum = 0; accCount = 0;
  accMin = 0x7FFFFFFF; accMax = -0x7FFFFFFF;
}

bool accAdd(long raw, uint8_t need, long &avgOut) {
  accSum += raw;
  if (raw < accMin) accMin = raw;
  if (raw > accMax) accMax = raw;
  accCount++;
  if (accCount >= need) { avgOut = accSum / accCount; return true; }
  return false;
}

// ======================================================================
// TICKET (kg and g, same value as the LCD)
// ======================================================================
void printTicket(long g) {
  Serial.println();
  Serial.println(F("========================"));
  Serial.println(F("     WEIGHT TICKET"));
  Serial.println(F("========================"));
  Serial.printf("Ticket # : %lu\n", (unsigned long)ticketNumber++);
  Serial.printf("Weight   : %ld.%03ld kg\n", g / 1000, g % 1000);
  Serial.printf("Weight   : %ld g\n", g);
  Serial.println(F("Status   : STABLE"));
  Serial.println(F("------------------------"));
  Serial.println(F("Thank You"));
  Serial.println(F("========================"));
  Serial.println();
}

// ======================================================================
// ZERO (TARE) - state machine: MODE_TARE collects samples across loop() calls
// ======================================================================
void startTare() {
  mode = MODE_TARE;
  accStart();
}

// Button / 'T' request: only from normal run; if the HX711 is busy the collector just waits (retry).
void requestTare() {
  if (mode == MODE_RUN) {
    startTare();
    Serial.println(F("[TARE] Zeroing..."));
  } else if (mode == MODE_WARMUP) {
    Serial.println(F("[INFO] Warming up - zero is automatic when done"));
  }
}

void finishTare(long avgRaw, uint32_t now) {
  zeroRaw = avgRaw;
  aztOffsetG = 0.0f;
  resetFilters();
  currentGrams = 0;
  alarmState = ALARM_NONE;
  mode = MODE_RUN;
  showZeroed = true;
  zeroedMsgStart = now;
  lastDisplayMs = 0;           // force immediate LCD refresh
  Serial.println(F("[TARE] ZEROED"));
}

// ======================================================================
// CALIBRATION - non-blocking, driven by serial input
// ======================================================================
void startCalibration() {
  if (mode != MODE_RUN) return;
  mode = MODE_CAL_WAIT_EMPTY;
  Serial.println(F("\n--- TWO-POINT CALIBRATION (X = cancel) ---"));
  Serial.printf("Tip: use a mass of at least %.0f g for best accuracy.\n", RATED_CAPACITY_G * CAL_GOOD_MASS_FRAC);
  Serial.println(F("1) Make the platform EMPTY, then send Y"));
}

void cancelCalibration() {
  if (mode >= MODE_CAL_WAIT_EMPTY && mode <= MODE_CAL_MEASURE) {
    mode = MODE_RUN;
    resetFilters();
    Serial.println(F("[CAL] Cancelled"));
  }
}

void finishMassEntry() {
  massBuf[massLen] = '\0';
  float m = atof(massBuf);
  massLen = 0;
  if (m < CAL_MIN_MASS_G || m > RATED_CAPACITY_G) {
    Serial.printf("[CAL] Mass must be %.0f to %.0f g. Try again (or X):\n", CAL_MIN_MASS_G, RATED_CAPACITY_G);
    return;
  }
  if (m < RATED_CAPACITY_G * CAL_GOOD_MASS_FRAC) {
    Serial.println(F("[CAL] Note: a light mass gives a less accurate factor."));
  }
  calMassG = m;
  accStart();
  calSettleUntil = millis() + CAL_SETTLE_MASS_MS;   // let the mass settle before sampling
  mode = MODE_CAL_MEASURE;
  Serial.printf("[CAL] Reading %.0f g mass (keep still, ~%lu s)...\n", calMassG,
                (unsigned long)((CAL_SETTLE_MASS_MS + 1000UL * CAL_SAMPLES / 10) / 1000));
}

void finishCalibration(long avgRaw, uint32_t now) {
  float delta  = (float)(avgRaw - calZeroRaw);
  float spread = (float)(accMax - accMin);
  float f = delta / calMassG;
  if (delta <= 0.0f) {
    Serial.println(F("[CAL] ERROR: reading did not increase. Swap A+/A- or check the mass."));
  } else if (spread > 0.01f * delta) {
    Serial.println(F("[CAL] ERROR: reading unstable. Hold still and retry."));
  } else if (f < CAL_FACTOR_MIN || f > CAL_FACTOR_MAX) {
    Serial.printf("[CAL] ERROR: factor %.2f outside %.0f..%.0f. Check mass/wiring.\n", f, CAL_FACTOR_MIN, CAL_FACTOR_MAX);
  } else {
    calibrationFactor = f;
    isCalibrated = true;
    saveCalibration(f);
    Serial.printf("[CAL] SAVED: %.2f counts/g. Remove the mass; re-zero in %lu s.\n",
                  f, (unsigned long)(CAL_REMOVE_MS / 1000));
    mode = MODE_CAL_REMOVE;
    calRemoveStart = now;
    return;
  }
  mode = MODE_RUN;
  resetFilters();
}

// ======================================================================
// INPUTS
// ======================================================================
// Debounce: state changes only after the pin is steady for 50 ms; acts once per press.
void handleButton(uint32_t now) {
  static bool lastRead = HIGH, stableState = HIGH;
  static uint32_t tChange = 0;
  bool r = digitalRead(TARE_BUTTON);
  if (r != lastRead) { lastRead = r; tChange = now; }
  if ((now - tChange) >= DEBOUNCE_MS && r != stableState) {
    stableState = r;
    if (stableState == LOW) requestTare();
  }
}

void cmdTicket() {
  if (mode != MODE_RUN || sensorFault)        Serial.println(F("[INFO] No ticket: scale not ready"));
  else if (alarmState != ALARM_NONE)          Serial.println(F("[INFO] No ticket: overload/underload"));
  else if (isLocked && currentGrams >= MIN_TICKET_G) {
    printTicket(currentGrams);
    autoTicketArmed = false;                  // avoid a duplicate auto ticket for this weighing
  } else Serial.println(F("[INFO] No ticket: weight not stable or below 20 g"));
}

// 'R': unrounded reading (0.1 g) to check accuracy against a known mass.
void cmdPrecise() {
  if (mode != MODE_RUN || !lastMeanOk) Serial.println(F("[READ] not available yet"));
  else Serial.printf("[READ] %.1f g (%.4f kg) %s\n", lastMean, lastMean / 1000.0f,
                     isStable ? "stable" : "NOT stable yet");
}

// Serial parser: single-letter commands work with any line ending; digits only in mass entry.
void handleSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (mode == MODE_CAL_WAIT_MASS) {
      if (c == '\r' || c == '\n') { if (massLen > 0) finishMassEntry(); }
      else if ((c >= '0' && c <= '9') || c == '.') { if (massLen < sizeof(massBuf) - 1) massBuf[massLen++] = c; }
      else if (c == 'x' || c == 'X') { massLen = 0; cancelCalibration(); }
      continue;
    }

    if (c == '\r' || c == '\n' || c == ' ') continue;
    switch (toupper(c)) {
      case 'P': cmdTicket(); break;
      case 'T': requestTare(); break;
      case 'C': startCalibration(); break;
      case 'X': cancelCalibration(); break;
      case 'R': cmdPrecise(); break;
      case 'D':
        debugStream = !debugStream;
        Serial.printf("[DEBUG] stream %s\n", debugStream ? "ON" : "OFF");
        break;
      case 'Y':
        if (mode == MODE_CAL_WAIT_EMPTY) {
          accStart();
          calSettleUntil = millis() + CAL_SETTLE_ZERO_MS;
          mode = MODE_CAL_ZERO;
          Serial.println(F("[CAL] Reading zero..."));
        }
        break;
      default: break;
    }
  }
}

// ======================================================================
// MEASUREMENT PIPELINE (runs once per new HX711 sample)
// ======================================================================
void processSample(long raw, uint32_t now) {
  float g = (float)(raw - zeroRaw) / calibrationFactor - aztOffsetG;

  float med = medianPush(g);          // 1) reject spikes
  filtered  = emaUpdate(med);         // 2) adaptive smoothing
  windowPush(med);                    // 3) unbiased samples for stability maths

  float mean = 0, range = 0, slope = 0;
  bool ok = windowEvaluate(mean, range, slope);
  isStable = ok && range <= MAX_RANGE_G && fabsf(slope) <= MAX_SLOPE_GPS;
  if (ok) { lastMean = mean; lastMeanOk = true; }

  updateAlarm(filtered);

  // Creep lock: freeze the window mean once stable; release on a real change or load removed.
  if (isLocked) {
    if (fabsf(filtered - lockedWeight) > UNLOCK_DELTA_G || filtered < EMPTY_BAND_G) isLocked = false;
  } else if (isStable && mean > EMPTY_BAND_G && alarmState == ALARM_NONE) {
    isLocked = true;
    lockedWeight = mean;
  }

  // Auto-zero tracking: when empty, stable and unlocked, nudge the offset by 0.2 g every 2 s.
  if (!isLocked && isStable && alarmState == ALARM_NONE &&
      fabsf(mean) <= AZT_LIMIT_G && (now - lastAztMs) >= AZT_PERIOD_MS) {
    lastAztMs = now;
    if (mean > AZT_DEADBAND_G && aztOffsetG < AZT_MAX_TOTAL_G)       aztOffsetG += AZT_NUDGE_G;
    else if (mean < -AZT_DEADBAND_G && aztOffsetG > -AZT_MAX_TOTAL_G) aztOffsetG -= AZT_NUDGE_G;
  }

  // Displayed value: locked -> exact nearest 10 g of the locked mean; moving -> hysteresis.
  if (isLocked) currentGrams = roundStep(lockedWeight);
  else          currentGrams = quantizeHyst(filtered, currentGrams);

  // Auto ticket: once per weighing, only when locked-stable; re-arm when the load is removed.
  if (alarmState == ALARM_NONE && isLocked && currentGrams >= MIN_TICKET_G && autoTicketArmed) {
    printTicket(currentGrams);
    autoTicketArmed = false;
  }
  if (!isLocked && filtered < EMPTY_BAND_G) autoTicketArmed = true;

  if (debugStream && (now - lastDebugMs) >= DEBUG_PERIOD_MS) {
    lastDebugMs = now;
    Serial.printf("raw=%ld g=%.1f med=%.1f ema=%.1f mean=%.1f rng=%.1f slp=%.2f stab=%d lock=%d disp=%ld azt=%.1f\n",
                  raw, g, med, filtered, mean, range, slope, isStable, isLocked, currentGrams, aztOffsetG);
  }
}

// ======================================================================
// STATUS LED (D4): blinking = measuring/WAIT, solid = STABLE, fast = alarm or fault
// ======================================================================
void ledWrite(bool on) {
  digitalWrite(LED_PIN, (on == LED_ACTIVE_HIGH) ? HIGH : LOW);
}

// Same condition the LCD uses to print STABLE, so the LED always matches the screen.
bool showsStable() {
  return mode == MODE_RUN && alarmState == ALARM_NONE && !sensorFault && (isLocked || isStable);
}

void updateLed(uint32_t now) {
  static uint32_t tToggle = 0;
  static bool on = false;

  if (showsStable()) {                       // solid ON
    if (!on) { on = true; ledWrite(true); }
    return;
  }
  uint32_t period = (sensorFault || alarmState != ALARM_NONE) ? LED_FAST_MS : LED_BLINK_MS;
  if ((now - tToggle) >= period) {           // blink
    tToggle = now;
    on = !on;
    ledWrite(on);
  }
}

// ======================================================================
// LCD (writes a row only when its text changed -> no flicker, alarms drawn once)
// ======================================================================
char lcdPrev1[17] = "", lcdPrev2[17] = "";

void lcdShow(const char *a, const char *b) {
  char l1[17], l2[17];
  snprintf(l1, sizeof(l1), "%-16s", a);
  snprintf(l2, sizeof(l2), "%-16s", b);
  if (strcmp(l1, lcdPrev1) != 0) { lcd.setCursor(0, 0); lcd.print(l1); strcpy(lcdPrev1, l1); }
  if (strcmp(l2, lcdPrev2) != 0) { lcd.setCursor(0, 1); lcd.print(l2); strcpy(lcdPrev2, l2); }
}

void updateDisplay(uint32_t now) {
  if ((now - lastDisplayMs) < DISPLAY_PERIOD_MS) return;
  lastDisplayMs = now;

  static uint32_t lastRefresh = 0;
  if ((now - lastRefresh) > 5000) { lastRefresh = now; lcdPrev1[0] = lcdPrev2[0] = '\0'; } // repaint if LCD glitched

  char a[24], b[24];
  if (sensorFault) { lcdShow("HX711 ERROR", "Check wiring"); return; }

  switch (mode) {
    case MODE_WARMUP: {
      uint32_t el = now - warmupStart;
      if (el < SPLASH_MS) {
        snprintf(b, sizeof(b), "MAX WEIGHT-%.0fkg", CAPACITY_KG);
        lcdShow("DIGITAL SCALE", b);
      } else {
        uint32_t rem = (el >= WARMUP_MS) ? 0 : (WARMUP_MS - el + 999) / 1000;
        snprintf(b, sizeof(b), "Ready in: %2lu s", (unsigned long)rem);
        lcdShow("WARMING UP", b);
      }
      break;
    }
    case MODE_TARE:           lcdShow("ZEROING...", "Keep scale empty"); break;
    case MODE_CAL_WAIT_EMPTY: lcdShow("CALIBRATION", "Empty, send Y"); break;
    case MODE_CAL_ZERO:       lcdShow("CALIBRATION", "Reading zero..."); break;
    case MODE_CAL_WAIT_MASS:  lcdShow("CALIBRATION", "Enter mass (g)"); break;
    case MODE_CAL_MEASURE:    lcdShow("CALIBRATION", "Reading mass..."); break;
    case MODE_CAL_REMOVE:     lcdShow("CAL SAVED", "Remove weight"); break;
    case MODE_RUN:
      if (showZeroed && (now - zeroedMsgStart) < ZEROED_MSG_MS) { lcdShow("ZEROED", "Ready to weigh"); break; }
      showZeroed = false;
      if (alarmState == ALARM_OVERLOAD)       lcdShow("! OVERLOAD !", "Remove load");
      else if (alarmState == ALARM_UNDERLOAD) lcdShow("! UNDERLOAD !", "Press ZERO (D7)");
      else {
        snprintf(a, sizeof(a), "Weight: %5ld g", currentGrams);
        snprintf(b, sizeof(b), "%ld.%03ld kg %s", currentGrams / 1000, currentGrams % 1000,
                 (isLocked || isStable) ? "STABLE" : "WAIT");
        lcdShow(a, b);
      }
      break;
  }
}

// ======================================================================
// SETUP / LOOP
// ======================================================================
void setup() {
  // Radio off: Wi-Fi current spikes add noise to the HX711 supply and hurt accuracy.
  WiFi.persistent(false);
  WiFi.mode(WIFI_OFF);
  WiFi.forceSleepBegin();
  delay(1);

  Serial.begin(115200);
  Serial.println();
  pinMode(TARE_BUTTON, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  ledWrite(false);
  EEPROM.begin(EEPROM_SIZE);
  Wire.begin(LCD_SDA, LCD_SCL);
  lcd.init();
  lcd.backlight();
  scale.begin(HX711_DOUT, HX711_SCK);

  if (loadCalibration(calibrationFactor)) {
    isCalibrated = true;
    Serial.printf("[INIT] Calibration loaded from EEPROM: %.2f counts/g\n", calibrationFactor);
  } else {
    calibrationFactor = DEFAULT_CAL_FACTOR;
    isCalibrated = false;
    Serial.printf("[INIT] NOT CALIBRATED: nominal %.2f counts/g. Send C to calibrate (needed for accuracy).\n", calibrationFactor);
  }

  lastSampleMs = millis();
  warmupStart  = millis();
  mode = MODE_WARMUP;

  Serial.printf("DIGITAL SCALE - Team T020 (%.0f kg, %.0f g resolution)\n", CAPACITY_KG, STEP_G);
  Serial.printf("Warming up %lu s, then automatic zero. Keep the platform empty.\n", (unsigned long)(WARMUP_MS / 1000));
  Serial.println(F("Commands: P=ticket  T=zero  C=calibrate  R=precise  D=debug  X=cancel"));
}

void loop() {
  uint32_t now = millis();

  // One non-blocking HX711 read per loop, only when a sample is ready.
  long raw = 0;
  bool have = false;
  if (scale.is_ready()) { raw = scale.read(); have = true; lastSampleMs = now; }

  // Sensor watchdog: report a fault once, recover automatically.
  bool fault = (now - lastSampleMs) > SENSOR_TIMEOUT_MS;
  if (fault && !sensorFault) Serial.println(F("[ERROR] HX711 not responding - check wiring"));
  if (!fault && sensorFault) {
    Serial.println(F("[INFO] HX711 recovered"));
    resetFilters();
    if (mode == MODE_TARE || mode == MODE_CAL_ZERO || mode == MODE_CAL_MEASURE) accStart();
  }
  sensorFault = fault;

  handleButton(now);
  handleSerial();

  long avg = 0;
  switch (mode) {
    case MODE_WARMUP:
      if (have) warmSamples++;
      if ((now - warmupStart) >= WARMUP_MS) {
        float sps = warmSamples * 1000.0f / (float)(now - warmupStart);
        Serial.printf("[INFO] Warm-up done. HX711 rate ~%.0f samples/s\n", sps);
        if (sps > 40.0f) Serial.println(F("[TIP] 80 SPS detected (RATE pin high). 10 SPS (RATE to GND) is less noisy and more accurate."));
        Serial.println(F("[INFO] Zeroing..."));
        startTare();
      }
      break;
    case MODE_TARE:
      if (have && accAdd(raw, TARE_SAMPLES, avg)) finishTare(avg, now);
      break;
    case MODE_RUN:
      if (have) processSample(raw, now);
      break;
    case MODE_CAL_ZERO:
      if (have && now >= calSettleUntil && accAdd(raw, CAL_SAMPLES, avg)) {
        calZeroRaw = avg;
        while (Serial.available()) Serial.read();   // drop stray line endings
        massLen = 0;
        mode = MODE_CAL_WAIT_MASS;
        Serial.println(F("2) Place a known mass, type its value in GRAMS (e.g. 2000) and press Enter"));
      }
      break;
    case MODE_CAL_MEASURE:
      if (have && now >= calSettleUntil && accAdd(raw, CAL_SAMPLES, avg)) finishCalibration(avg, now);
      break;
    case MODE_CAL_REMOVE:
      if ((now - calRemoveStart) >= CAL_REMOVE_MS) startTare();
      break;
    default: break;   // MODE_CAL_WAIT_EMPTY / MODE_CAL_WAIT_MASS: waiting for the user
  }

  updateLed(now);
  updateDisplay(now);
  yield();            // keep the ESP8266 watchdog fed
}