#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include "ScaleProtocol.h"
#include <avr/wdt.h>
#include <avr/cpufunc.h>

const byte PIN_DOUT   = A2;
const byte PIN_SCK    = A3;
const byte PIN_BTN    = A1;
const byte PIN_BUZZER = A0;

const byte DIGIT_PINS[3] = {2, 3, 4};
const byte SEG_PINS[8]   = {5, 6, 7, 8, 9, 10, 11, 12};

const byte PIN_LED_GREEN = 0;
const byte PIN_LED_RED   = 1;

const uint8_t I2C_ADDR = 0x2B;
// Opt in only for bench diagnostics. No periodic or per-dose log in production.
constexpr bool kScaleDebugLog = false;

const uint16_t SCAN_INTERVAL_US = 2000;
const uint32_t BTN_DEBOUNCE_MS  = 50;
const uint32_t BTN_LONG_MS      = 3000;
const uint32_t INACTIVITY_MS    = 60000;
const float    MAJOR_CHANGE_G   = 1.0f;
const uint32_t BUZZER_ON_MS     = 50;

float g_scale = 420.0f;
long g_tareOffset = 0;
float CAL_WEIGHT_G = 500.0f;

const uint8_t FILTER_WINDOW = 6;
float g_filterAccum = 0.0f;
uint8_t g_filterCount = 0;

uint16_t g_weight_x10 = 0;

constexpr uint8_t SEG_A = 1 << 0;
constexpr uint8_t SEG_B = 1 << 1;
constexpr uint8_t SEG_C = 1 << 2;
constexpr uint8_t SEG_D = 1 << 3;
constexpr uint8_t SEG_E = 1 << 4;
constexpr uint8_t SEG_F = 1 << 5;
constexpr uint8_t SEG_G = 1 << 6;

const uint8_t DIGIT_GLYPH[10] = {
  (SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F),
  (SEG_B | SEG_C),
  (SEG_A | SEG_B | SEG_D | SEG_E | SEG_G),
  (SEG_A | SEG_B | SEG_C | SEG_D | SEG_G),
  (SEG_F | SEG_G | SEG_B | SEG_C),
  (SEG_A | SEG_F | SEG_G | SEG_C | SEG_D),
  (SEG_A | SEG_F | SEG_E | SEG_D | SEG_C | SEG_G),
  (SEG_A | SEG_B | SEG_C),
  (SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F | SEG_G),
  (SEG_A | SEG_B | SEG_C | SEG_D | SEG_F | SEG_G)
};

const uint8_t GLYPH_BLANK = 0x00;
const uint8_t GLYPH_C = (SEG_A | SEG_F | SEG_E | SEG_D);
const uint8_t GLYPH_A = (SEG_A | SEG_B | SEG_C | SEG_E | SEG_F | SEG_G);
const uint8_t GLYPH_L = (SEG_F | SEG_E | SEG_D);
const uint8_t GLYPH_S = (SEG_A | SEG_F | SEG_G | SEG_C | SEG_D);
const uint8_t GLYPH_E = (SEG_A | SEG_F | SEG_G | SEG_E | SEG_D);
const uint8_t GLYPH_t = (SEG_F | SEG_E | SEG_D | SEG_G);
const uint8_t GLYPH_H = (SEG_F | SEG_E | SEG_B | SEG_C | SEG_G);
const uint8_t GLYPH_I = (SEG_B | SEG_C);

volatile uint8_t g_glyph[3] = {0, 0, 0};
volatile bool g_dp[3] = {false, false, false};
uint8_t g_scanIdx = 0;
uint32_t g_lastScan = 0;
bool g_displayEnabled = false;
volatile bool g_overflowDisplay = false;

enum UIMode : uint8_t {
  MODE_IDLE = 0,
  MODE_READING = 1,
  MODE_CAL_WAIT_WEIGHT = 2
};

UIMode g_mode = MODE_IDLE;

float g_lastSignificant = 0.0f;
uint32_t g_lastChangeMs = 0;

bool btn_lastReading = HIGH;
bool btn_stable = HIGH;
uint32_t btn_lastDebounce = 0;
bool btn_pressed = false;
uint32_t btn_pressStart = 0;
bool btn_longFired = false;

// Only the mailbox, poll flag and published reply cross the Wire ISR boundary.
volatile uint8_t g_pending = 0;
volatile uint16_t g_requestId = 0, g_requestTarget = 0;
volatile bool g_polled = false;
volatile uint8_t g_reply[scale_v2::ReplySize] = {};
uint16_t g_dose = 0, g_targetX10 = 0, g_sample = 0;
uint8_t g_flags = 0;
uint32_t g_lastPoll = 0, g_lastConversion = 0, g_jobStarted = 0;
uint32_t g_lastPrintMs = 0, g_beepStart = 0;
bool g_beeping = false, g_failed = false;
enum Job : uint8_t { Reading, StartupTare, ButtonTare, DoseTare, CalTare, CalCapture };
Job g_job = Reading;
int64_t g_sum = 0;
uint8_t g_count = 0;

const int EEPROM_ADDR = 0;
const uint32_t EEPROM_MAGIC_SCALE = 0x53434C45UL;

uint16_t sum16_bytes(const uint8_t* p, size_t n) {
  uint32_t s = 0;
  for (size_t i = 0; i < n; ++i) {
    s += p[i];
  }
  return (uint16_t)(s & 0xFFFF);
}

void eepromSaveScaleOnly() {
  struct {
    uint32_t magic;
    float scale;
    uint16_t sum;
  } pd;

  pd.magic = EEPROM_MAGIC_SCALE;
  pd.scale = g_scale;
  pd.sum = sum16_bytes(
    reinterpret_cast<const uint8_t*>(&pd.scale),
    sizeof(pd.scale)
  );

  EEPROM.put(EEPROM_ADDR, pd);
  Serial.println(F("EEPROM: saved scale."));
}

bool eepromLoadScaleOnly() {
  struct {
    uint32_t magic;
    float scale;
    uint16_t sum;
  } pd;

  EEPROM.get(EEPROM_ADDR, pd);

  uint16_t calc = sum16_bytes(
    reinterpret_cast<const uint8_t*>(&pd.scale),
    sizeof(pd.scale)
  );

  if (pd.magic == EEPROM_MAGIC_SCALE &&
      pd.sum == calc &&
      isfinite(pd.scale) &&
      pd.scale != 0.0f) {
    g_scale = pd.scale;  // A reversed load cell must keep its calibrated sign.
    Serial.println(F("EEPROM: loaded scale."));
    return true;
  }

  return false;
}

inline void setGreenLED(bool on) {
  digitalWrite(PIN_LED_GREEN, on ? HIGH : LOW);
}

inline void setRedLED(bool on) {
  digitalWrite(PIN_LED_RED, on ? HIGH : LOW);
}

static const bool HX_INVERT_SIGN = true;

// Poll DOUT as a level so a missed falling edge cannot stop sampling.
// Keep just each HIGH pulse atomic, leaving interrupts enabled between bits.
bool readConversion(long& value) {
  uint32_t bits = 0;
  for (byte i = 0; i < 25; ++i) {
    noInterrupts();
    digitalWrite(PIN_SCK, HIGH);
    delayMicroseconds(1);
    if (i < 24) bits = (bits << 1) | (digitalRead(PIN_DOUT) ? 1UL : 0UL);
    digitalWrite(PIN_SCK, LOW);
    interrupts();
    delayMicroseconds(1);
  }
  if (digitalRead(PIN_DOUT) == LOW || bits == 0x800000UL || bits == 0x7FFFFFUL)
    return false;  // Stuck LOW or converter saturation.
  if (bits & 0x800000UL) bits |= 0xFF000000UL;
  const int32_t raw = int32_t(bits);
  value = HX_INVERT_SIGN ? -raw : raw;
  return true;
}

inline void display_allDigitsOff() {
  digitalWrite(DIGIT_PINS[0], LOW);
  digitalWrite(DIGIT_PINS[1], LOW);
  digitalWrite(DIGIT_PINS[2], LOW);
}

inline void display_writeSegments(uint8_t glyph, bool dpOn) {
  for (uint8_t i = 0; i < 7; i++) {
    digitalWrite(SEG_PINS[i], (glyph & (1 << i)) ? HIGH : LOW);
  }

  digitalWrite(SEG_PINS[7], dpOn ? HIGH : LOW);
}

void display_scanStep() {
  uint32_t now = micros();

  if ((uint32_t)(now - g_lastScan) < SCAN_INTERVAL_US) {
    return;
  }

  g_lastScan = now;
  display_allDigitsOff();

  if (!g_displayEnabled) {
    return;
  }

  g_scanIdx = (g_scanIdx + 1) % 3;

  const uint8_t glyph = g_glyph[g_scanIdx];
  const bool dp = g_dp[g_scanIdx];

  display_writeSegments(glyph, dp);
  digitalWrite(DIGIT_PINS[g_scanIdx], HIGH);
}

void display_showCAL() {
  noInterrupts();
  g_glyph[0] = GLYPH_C;
  g_glyph[1] = GLYPH_A;
  g_glyph[2] = GLYPH_L;
  g_dp[0] = g_dp[1] = g_dp[2] = false;
  interrupts();
}

void display_showSET() {
  noInterrupts();
  g_glyph[0] = GLYPH_S;
  g_glyph[1] = GLYPH_E;
  g_glyph[2] = GLYPH_t;
  g_dp[0] = g_dp[1] = g_dp[2] = false;
  interrupts();
}

void display_showHI() {
  noInterrupts();
  g_glyph[0] = GLYPH_H;
  g_glyph[1] = GLYPH_I;
  g_glyph[2] = GLYPH_BLANK;
  g_dp[0] = g_dp[1] = g_dp[2] = false;
  interrupts();
}

void display_formatFromValue(float av) {
  noInterrupts();

  if (av >= 100.0f) {
    long iv = (long)(av + 0.5f);

    if (iv > 999) {
      iv = 999;
    }

    uint8_t d0 = (iv / 100) % 10;
    uint8_t d1 = (iv / 10) % 10;
    uint8_t d2 = iv % 10;

    g_glyph[0] = DIGIT_GLYPH[d0];
    g_glyph[1] = DIGIT_GLYPH[d1];
    g_glyph[2] = DIGIT_GLYPH[d2];

    g_dp[0] = g_dp[1] = g_dp[2] = false;
  } else {
    long scaled = (long)(av * 10.0f + 0.5f);

    if (scaled >= 1000) {
      long iv = 100;
      uint8_t d0 = (iv / 100) % 10;
      uint8_t d1 = (iv / 10) % 10;
      uint8_t d2 = iv % 10;

      g_glyph[0] = DIGIT_GLYPH[d0];
      g_glyph[1] = DIGIT_GLYPH[d1];
      g_glyph[2] = DIGIT_GLYPH[d2];

      g_dp[0] = g_dp[1] = g_dp[2] = false;
    } else {
      uint8_t d2 = scaled % 10;
      uint8_t d1 = (scaled / 10) % 10;
      uint8_t d0 = (scaled / 100) % 10;

      g_glyph[0] = (d0 == 0) ? GLYPH_BLANK : DIGIT_GLYPH[d0];
      g_glyph[1] = DIGIT_GLYPH[d1];
      g_glyph[2] = DIGIT_GLYPH[d2];

      g_dp[0] = false;
      g_dp[1] = true;
      g_dp[2] = false;
    }
  }

  interrupts();
}

void enterIdle() {
  g_mode = MODE_IDLE;
  g_displayEnabled = false;
  setGreenLED(false);
}

void enterReading(float currentVal) {
  g_mode = MODE_READING;
  g_displayEnabled = true;
  setGreenLED(true);
  g_lastSignificant = currentVal;
  g_lastChangeMs = millis();
}

void enterCal() {
  g_mode = MODE_CAL_WAIT_WEIGHT;
  g_displayEnabled = true;
  setGreenLED(false);
  display_showCAL();
}

void publish() {
  uint8_t bytes[scale_v2::ReplySize] = {scale_v2::Version, g_flags};
  scale_v2::put16(bytes + 2, g_dose);
  scale_v2::put16(bytes + 4, g_sample);
  scale_v2::put16(bytes + 6, g_weight_x10);
  bytes[8] = scale_v2::crc(bytes, 8);
  noInterrupts();
  for (uint8_t i = 0; i < sizeof(bytes); ++i) g_reply[i] = bytes[i];
  interrupts();
}

void onI2CReceive(int count) {
  uint8_t b[scale_v2::CommandSize];
  int n = 0;
  while (Wire.available()) {
    const uint8_t byteRead = Wire.read();
    if (n < int(sizeof(b))) b[n] = byteRead;
    ++n;
  }
  if (count != int(sizeof(b)) || n != count || b[0] != scale_v2::Version ||
      b[6] != scale_v2::crc(b, 6)) return;
  const uint16_t id = scale_v2::get16(b + 2), target = scale_v2::get16(b + 4);
  if (!id) return;
  if (b[1] == scale_v2::Arm) {
    if (g_pending || !target || target > scale_v2::MaxWeight) return;
  } else if (b[1] != scale_v2::Cancel || target || (g_pending && g_requestId != id)) {
    return;
  }
  g_requestId = id;
  g_requestTarget = target;
  g_pending = b[1];
}

void onI2CRequest() {
  uint8_t b[scale_v2::ReplySize];
  for (uint8_t i = 0; i < sizeof(b); ++i) b[i] = g_reply[i];
  Wire.write(b, sizeof(b));
  g_polled = true;  // Reading never clears the target latch or advances the sample.
}

void stopBeep() {
  g_beeping = false;
  digitalWrite(PIN_BUZZER, LOW);
}

void startJob(uint8_t job) {
  stopBeep();
  g_job = Job(job);
  g_jobStarted = g_lastConversion = millis();
  g_count = g_filterCount = 0;
  g_sum = 0;
  g_filterAccum = 0;
  g_sample = g_weight_x10 = 0;
  g_failed = g_overflowDisplay = false;
  g_flags = 0;
  setRedLED(false);
  g_displayEnabled = true;
  if (job == CalTare || job == CalCapture) enterCal();
  else display_showSET();
  publish();
}

void failSensor() {
  g_failed = true;
  g_job = Reading;
  g_mode = MODE_READING;
  g_flags = scale_v2::Failure;
  setRedLED(true);
  g_displayEnabled = true;
  display_showHI();
  publish();
}

void endDose() {
  g_dose = g_targetX10 = 0;
  g_flags = 0;
  if (g_job == DoseTare) failSensor();  // No valid tare was completed.
  publish();
}

void serviceRequests() {
  noInterrupts();
  const uint8_t action = g_pending;
  const uint16_t id = g_requestId, target = g_requestTarget;
  g_pending = 0;
  const bool polled = g_polled;
  g_polled = false;
  interrupts();
  const uint32_t now = millis();
  if (polled) g_lastPoll = now;
  if (g_dose && (now - g_lastPoll >= 1000 || (action == scale_v2::Cancel && id == g_dose)))
    endDose();
  if (action != scale_v2::Arm || g_dose || g_job != Reading || g_mode == MODE_CAL_WAIT_WEIGHT)
    return;
  g_dose = id;
  g_lastPoll = now;
  g_targetX10 = target;
  startJob(DoseTare);
}

void pollButton() {
  const bool reading = digitalRead(PIN_BTN);
  const uint32_t now = millis();
  if (g_dose || g_job != Reading) {
    // A press begun during a dose cannot become a delayed tare on release.
    btn_stable = btn_lastReading = reading;
    btn_lastDebounce = now;
    btn_pressed = false;
    return;
  }
  if (reading != btn_lastReading) {
    btn_lastReading = reading;
    btn_lastDebounce = now;
  }
  if (now - btn_lastDebounce < BTN_DEBOUNCE_MS) return;
  if (reading != btn_stable) {
    btn_stable = reading;
    if (reading == LOW) {
      btn_pressed = true;
      btn_pressStart = now;
      btn_longFired = false;
    } else {
      if (btn_pressed && !btn_longFired)
        startJob(g_mode == MODE_CAL_WAIT_WEIGHT ? CalCapture : ButtonTare);
      btn_pressed = false;
    }
  }
  if (btn_pressed && !btn_longFired && now - btn_pressStart >= BTN_LONG_MS) {
    btn_longFired = true;
    startJob(CalTare);
  }
}

void finishJob() {
  const Job job = g_job;
  const long average = long(g_sum / g_count);
  g_job = Reading;
  if (job == CalCapture) {
    const long delta = average - g_tareOffset;
    if (!delta) { failSensor(); return; }
    g_scale = float(delta) / CAL_WEIGHT_G;
    eepromSaveScaleOnly();
  } else {
    g_tareOffset = average;
  }
  g_beeping = true;
  g_beepStart = millis();
  digitalWrite(PIN_BUZZER, HIGH);
  if (job == CalTare) {
    enterCal();
    Serial.println(F("Place 500 g and short-press to confirm."));
  } else {
    enterReading(0);
    if (job == ButtonTare || kScaleDebugLog) Serial.println(F("Tare complete."));
  }
}

void updateWeight(float grams) {
  if (!isfinite(grams)) { failSensor(); return; }
  const bool over = grams > 999.0f;
  const bool under = grams < -0.2f;  // Same near-zero tolerance as the Mega.
  if (grams < 0) grams = 0;
  if (over) grams = 999.0f;
  g_weight_x10 = uint16_t(grams * 10.0f + 0.5f);
  ++g_sample;  // Also advance on identical, independently measured weights.
  if (g_dose) {
    g_flags |= scale_v2::Valid;
    if (over) g_flags |= scale_v2::Over;
    if (under) g_flags |= scale_v2::Under;
    if (g_weight_x10 >= g_targetX10) {
      g_flags |= scale_v2::Hit;
      setRedLED(true);
    }
  }
  publish();
  g_overflowDisplay = over;
  if (g_mode == MODE_READING) {
    if (over) display_showHI();
    else display_formatFromValue(grams);
    if (fabsf(grams - g_lastSignificant) >= MAJOR_CHANGE_G) {
      g_lastSignificant = grams;
      g_lastChangeMs = millis();
    }
  }
}

void serviceSensor() {
  if (g_failed || (g_job == Reading && g_mode == MODE_CAL_WAIT_WEIGHT)) return;
  const uint32_t now = millis();
  if (now - g_lastConversion >= 250 || (g_job != Reading && now - g_jobStarted >= 4000)) {
    failSensor();
    return;
  }
  if (digitalRead(PIN_DOUT) != LOW) return;
  long raw;
  if (!readConversion(raw)) { failSensor(); return; }
  g_lastConversion = millis();
  if (g_job != Reading) {
    g_sum += raw;
    if (++g_count >= (g_job == CalCapture ? 32 : 20)) finishJob();
    return;
  }
  g_filterAccum += (raw - g_tareOffset) / g_scale;
  if (++g_filterCount >= FILTER_WINDOW) {
    updateWeight(g_filterAccum / g_filterCount);
    g_filterCount = 0;
    g_filterAccum = 0;
  }
}

void setup() {
  pinMode(PIN_SCK, OUTPUT);
  pinMode(PIN_DOUT, INPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  digitalWrite(PIN_SCK, LOW);

  for (uint8_t i = 0; i < 8; i++) {
    pinMode(SEG_PINS[i], OUTPUT);
    digitalWrite(SEG_PINS[i], LOW);
  }

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(DIGIT_PINS[i], OUTPUT);
    digitalWrite(DIGIT_PINS[i], LOW);
  }

  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  setGreenLED(false);
  setRedLED(false);

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  Serial.begin(115200);
  const uint8_t cause = RSTCTRL.RSTFR;
  RSTCTRL.RSTFR = cause;
  Serial.print(F("RSTFR="));
  Serial.println(cause);
  _PROTECTED_WRITE(WDT.CTRLA, WDT_PERIOD_512CLK_gc);

  Wire.begin(I2C_ADDR);
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);

  if (!eepromLoadScaleOnly()) Serial.println(F("Using default scale factor."));
  startJob(StartupTare);
}

void loop() {
  static uint32_t lastFeed;
  const uint32_t now = millis();
  if (now != lastFeed) { lastFeed = now; wdt_reset(); }
  if (g_beeping && now - g_beepStart >= BUZZER_ON_MS) stopBeep();
  display_scanStep();
  serviceRequests();
  pollButton();
  serviceSensor();
  if (g_job == Reading && !g_failed && g_mode == MODE_READING &&
      millis() - g_lastChangeMs >= INACTIVITY_MS) enterIdle();
  if (kScaleDebugLog && now - g_lastPrintMs >= 200) {
    g_lastPrintMs = now;
    Serial.print(F("weight_x10=")); Serial.print(g_weight_x10);
    Serial.print(F(" sample=")); Serial.print(g_sample);
    Serial.print(F(" flags=")); Serial.println(g_flags);
  }
}
