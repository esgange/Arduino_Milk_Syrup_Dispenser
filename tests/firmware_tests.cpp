// Run both production loops together, with separate GPIO and EEPROM.
#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include "Controller.h"
#define __AVR_ATmega2560__ 1
bool pins[100] = {};
unsigned starts = 0;
bool motorFaultInput = false, wet1 = false, wet2 = false;
int digitalRead(int pin) {
  if (pin == mbc2::kFaultPin) return !motorFaultInput;
  if (pin == A5) return wet1;
  if (pin == A8) return wet2;
  return LOW;
}
void digitalWrite(int pin, int level) {
  for (auto motor : mbc2::kMotorPins)
    if (pin == motor && level) ++starts;
  pins[pin] = level;
}
#include "../motor_board_controller_2/motor_board_controller_2.ino"

namespace nano {
EEPROMClass EEPROM;
bool clockHigh, ready, button, beep;
int pulses, grams, noiseX10;
void digitalWrite(int pin, int value) {
  if (pin == A0) beep = value;
  if (pin == A3) {
    clockHigh = value;
    if (value && ++pulses == 25) ready = false;
  }
}
int digitalRead(int pin) {
  if (pin == A1) return !button;
  assert(pin == A2);
  if (!ready) return HIGH;
  if (!clockHigh) return LOW;
  assert(pulses >= 1 && pulses <= 24);
  const uint32_t raw = 1000000 - grams * 420 - noiseX10 * 42;
  return (raw >> (24 - pulses)) & 1;
}
#include "../dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino"
}

void step(unsigned ms, bool sensor = true, bool scaleLoop = true) {
  while (ms--) {
    ++now;
    if (sensor && now % 13 == 0) { nano::ready = true; nano::pulses = 0; }
    if (scaleLoop) nano::loop();
    loop();
  }
}

void start(int target = 100) {
  Serial.send("dispense Sauce15 " + std::to_string(target) + " 50 50 15\n");
  step(10);
  assert(controller.phase() == Phase::Taring && nano::g_dose != 0);
}
void clear() {
  Serial.send("clear\n"); step(100);
  assert(!controller.busy() && controller.fault() == None && !nano::g_dose);
  nano::grams = 0;
}
void checkStopped() {
  assert(!pins[31] && controller.fault() == ScaleFault);
}
void checkReading(uint16_t tenths, const char* digits, bool decimal) {
  assert(nano::g_displayEnabled && nano::g_weight_x10 == tenths);
  assert(controller.hasWeight() && controller.weight() == tenths);
  for (int i = 0; i < 3; ++i) {
    const byte glyph = digits[i] == ' ' ? nano::GLYPH_BLANK : nano::DIGIT_GLYPH[digits[i] - '0'];
    assert(nano::g_glyph[i] == glyph && nano::g_dp[i] == (decimal && i == 1));
  }
}
void testZeroRetry() {
  nano::grams = 150; step(200);  // Existing cup and ingredients.
  const unsigned before = starts, sauceWrites = Wire.writes[1], milkWrites = Wire.writes[0];
  Serial.send("dispense sauce4 100 90 98 20\n");
  for (int i = 0; i < 1000 && controller.phase() != Phase::RelaySettle; ++i) step(1);
  assert(controller.phase() == Phase::RelaySettle && starts == before);
  const auto dose = nano::g_dose;
  nano::updateWeight(0.6f); step(50, false, false);
  assert(controller.phase() == Phase::Taring && !controller.fault() && starts == before);
  assert(controller.weight() == 6 && !pins[A4]);
  Serial.send("status\n"); step(20);
  assert(Serial.output.find("TARING | speed=HIGH | motor=Sauce4") != std::string::npos);
  // Feed 0.5 g through the simulated HX711, Nano filter and I2C reply.
  nano::noiseX10 = 5; step(700);
  assert(starts == before + 1 && pins[5] && controller.weight() == 5);
  nano::noiseX10 = 0;
  assert(nano::g_dose == dose && Wire.writes[1] == sauceWrites + 1 && Wire.writes[0] == milkWrites);
  nano::grams = 250; step(900);
  assert(!pins[5] && controller.phase() == Phase::Idle && controller.weight() == 1000);
  assert(Wire.writes[1] == sauceWrites + 2 && !nano::g_dose && starts == before + 1);
  clear();
}
void testTimeoutLow() {
  // Preloaded cup. Keep this tare and the same Nano session throughout.
  const unsigned before = starts, writes = Wire.writes[1];
  nano::grams = 150; step(250);
  Serial.send("dispense sauce4 100 90 98 4\n"); step(1200);
  const auto dose = nano::g_dose;
  const auto next = controller.nextId();
  assert(dose && pins[5] && pins[23]);
  nano::grams = 210; step(3000);
  assert(controller.extraLow() && !pins[5] && pins[23] && !pins[A4]);
  assert(Serial.output.find("[event] Timeout extension | up to 3 s LOW | motor=Sauce4") != std::string::npos);
  step(600);
  assert(pins[5] && !pins[23] && nano::g_dose == dose && controller.weight() == 600);
  assert(Wire.writes[1] == writes + 1 && !Wire.writes[0] && controller.nextId() == next);
  nano::grams = 250; step(1000);
  assert(!pins[5] && controller.phase() == Phase::Idle && controller.weight() == 1000);
  assert(Serial.output.find("[event] Completed | IDLE | motor=Sauce4 | weight=100.0 g") != std::string::npos);
  assert(!nano::g_dose && Wire.writes[1] == writes + 2 && starts == before + 2);
  clear();

  Serial.send("dispense sauce4 100 0 98 2\n"); step(4999);
  assert(controller.extraLow() && pins[5] && !pins[23] && !pins[A4]);
  step(10);
  assert(controller.fault() == Timeout && !pins[5] && pins[A4] && !nano::g_dose);
  step(5000); assert(!pins[5] && starts == before + 3 && controller.fault() == Timeout);
  assert(Serial.output.find("[event] FAULT Timeout | motor=Sauce4 | weight=0.0 g") != std::string::npos);
  clear();
}
void testDisplayAndDispense() {
  Serial.send("dispense Sauce4 100.5 0 50 15\n"); step(270);
  assert(nano::g_job == nano::Reading && nano::g_dose && !nano::g_sample);
  nano::grams = -10; step(1000);  // Fresh zeroes after tare allow the motor to start.
  assert(pins[5] && nano::g_flags == scale_v2::Valid);
  checkReading(0, " 00", true);
  // Feed individual filtered measurements and let the Mega read each over Wire.
  nano::updateWeight(12.3f); step(50, false, false);
  checkReading(123, "123", true);
  nano::updateWeight(-0.3f); step(50, false, false);
  assert(pins[5] && nano::g_flags == scale_v2::Valid);
  checkReading(0, " 00", true);
  nano::updateWeight(100.4f); step(50, false, false);
  assert(pins[5] && nano::g_flags == scale_v2::Valid);
  checkReading(1004, "100", false);
  nano::updateWeight(100.5f); step(50, false, false);
  checkReading(1005, "101", false);
  assert(!pins[5] && (nano::g_flags & scale_v2::Hit) && controller.phase() == Phase::Finishing);
  step(800);  // A subsequent negative average cannot undo the hit or restart.
  assert(!pins[5] && !controller.busy() && controller.fault() == None);
  clear();
}
int main() {
  now = UINT32_MAX - 1000;
  // The previous firmware left this pending record after an abort.
  uint8_t* record = EEPROM.memory;
  record[0] = 0xA5; record[1] = 0xD3;
  scale_v2::put16(record + 2, 0);
  scale_v2::put16(record + 4, 37);
  scale_v2::put16(record + 6, crc16(record + 1, 5));
  nano::setup(); setup(); step(499);
  assert(controller.nextId() == 37 && controller.fault() == None && !pins[23] && !pins[A4]);
  step(1); assert(pins[23] && !pins[49] && !starts && pins[A4]);
  step(49); assert(pins[A4]); step(1); assert(!pins[A4]);
  step(149); assert(!pins[A4]); step(1); assert(pins[A4]);
  step(50); assert(!pins[A4]);
  assert(Serial.output.find("Manual speed=HIGH\r\n") != std::string::npos);
  Serial.send("status\n"); step(10);
  assert(Serial.output.find("IDLE | speed=HIGH | Sauce scale=online | Milk scale=no reply\r\n") != std::string::npos);
  assert(pins[23] && !starts && Wire.reads[0] == 1 && Wire.reads[1] == 1);
  assert(!Wire.writes[0] && !Wire.writes[1] && !nano::g_dose);
  Serial.send("beep\n"); step(1);
  assert(pins[A4] && pins[23] && !starts && !pins[49]);
  step(50);
  assert(!pins[A4] && controller.nextId() == 37 && !nano::g_dose);
  assert(Serial.output.find("Buzzer test | 1 short beep\r\n") != std::string::npos);
  // A malformed write never leaves unread bytes or arms the next dose.
  uint8_t b[8] = {scale_v2::Version, 'A', 1, 0, 1, 0, 0, 0};
  b[6] = scale_v2::crc(b, 6);
  Wire.beginTransmission(0x2B); Wire.write(b, 8); Wire.endTransmission();
  b[6] ^= 1;
  Wire.beginTransmission(0x2B); Wire.write(b, 7); Wire.endTransmission();
  step(10); assert(!nano::g_dose);
  start(); step(100);
  Serial.send("status\n"); step(10);
  assert(Serial.output.find("Sauce scale=taring | Milk scale=not checked") != std::string::npos);
  assert(!starts && Wire.reads[0] == 1 && Wire.reads[1] == 3 && !Wire.writes[0]);
  step(840);
  assert(pins[31] && pins[23] && starts == 1 && !pins[A4]);
  nano::button = true; step(3200); nano::button = false; step(100);
  assert(nano::g_job == nano::Reading && nano::g_dose && pins[31]);
  nano::grams = 60; step(200);
  assert(!pins[31] && pins[23]);
  step(600); assert(pins[31] && !pins[23] && starts == 2);
  nano::grams = 100; step(850);
  assert(!pins[31] && !nano::g_dose && !controller.busy() && controller.fault() == None);
  // Previous target and hit must not leak into a smaller new dispense.
  nano::grams = 0; start(50); step(3600); assert(pins[31]);
  Serial.send("abort\n"); step(20);
  assert(controller.fault() == Aborted && !nano::g_dose && !pins[31]);
  clear();
  start(); step(400, false); checkStopped(); clear();  // DOUT never ready during tare
  start(); step(3600); assert(pins[31]);
  step(300, false, false); checkStopped(); clear();  // ISR answers from a frozen loop
  start(); step(3600); nano::grams = 60; step(180); assert(!pins[31]);
  const unsigned stopped = starts;
  step(700, false, false); assert(stopped == starts); checkStopped(); clear();
  start(999); step(1000); nano::grams = 999; step(900);
  assert(controller.phase() == Phase::Idle && controller.weight() == 9990 && !controller.fault());
  clear();
  start(999); step(1000); assert(pins[31]);
  nano::updateWeight(999.1f);
  assert(nano::g_weight_x10 == 9990 && nano::g_overflowDisplay);
  assert(nano::g_flags == (scale_v2::Valid | scale_v2::Hit | scale_v2::Over));
  step(50, false, false);
  assert(!pins[31] && controller.fault() == OverLoad);
  step(200); assert(!nano::g_dose && controller.fault() == OverLoad);
  clear();
  start(999); step(3600); nano::grams = 1100; step(200);
  assert(!pins[31] && controller.fault() == OverLoad); clear();
  testZeroRetry();
  testTimeoutLow();
  testDisplayAndDispense();
  start(); Wire.corrupt = true; step(100); checkStopped(); Wire.corrupt = false; clear();
  assert(Serial.output.find("[event] FAULT ScaleFault | Sauce scale invalid reply | motor=Sauce15") != std::string::npos);
  start(); Wire.legacy = true; step(100); checkStopped(); Wire.legacy = false; clear();
  nano::enterCal();
  Serial.send("dispense Sauce15 100 50 50 10\n"); step(200);
  checkStopped(); assert(nano::g_mode == nano::MODE_CAL_WAIT_WEIGHT && !nano::g_dose);
  nano::startJob(nano::CalTare); step(400);
  nano::grams = -500; nano::startJob(nano::CalCapture); step(500);
  assert(nano::g_scale == -420);
  nano::g_scale = 1;
  assert(nano::eepromLoadScaleOnly() && nano::g_scale == -420);
  step(150); assert(nano::g_weight_x10 == 5000);
  assert(!nano::beep); now += 0x80000000UL; step(1); assert(!nano::beep);
  clear();
  Serial.send("trigger Sauce15 5\n"); step(160); assert(pins[31]);
  Serial.send(std::string(63, 'x')); step(2);
  assert(!pins[31] && controller.fault() == LinkFault);
  Serial.send("rinse 1\n"); step(50); assert(!pins[49]);
  clear();
  // Exercise the production input pins and both tick paths in each loop.
  Serial.send("rinse 10\n"); step(200); assert(pins[49]);
  wet1 = true; step(2000);
  wet1 = false; wet2 = true; step(3000);
  assert(pins[49] && controller.fault() == None);
  step(1); assert(!pins[49] && controller.fault() == LeakFault && pins[A4]);
  step(20);
  assert(Serial.output.find("[event] FAULT LeakFault | leak sensor 2 | motor=Rinser") != std::string::npos);
  step(1200);
  const auto logged = Serial.output.size();
  for (int i = 0; i < 21000; ++i) { step(1); assert(!pins[A4]); }
  assert(controller.fault() == LeakFault && Serial.output.size() == logged);
  wet2 = false; step(501); clear();
  motorFaultInput = true; step(1000);
  assert(controller.fault() == None);
  step(1); assert(controller.fault() == MotorFault);
  step(850);
  for (int i = 0; i < 21000; ++i) { step(1); assert(!pins[A4]); }
  assert(controller.fault() == MotorFault);
  motorFaultInput = false; step(501); clear();
  // A stale Nano session outlives the Mega reset. Status polling must let it expire.
  b[6] = scale_v2::crc(b, 6);
  Wire.beginTransmission(0x2B); Wire.write(b, 7); Wire.endTransmission();
  step(10); assert(nano::g_dose == 1);
  const unsigned before = starts, writes = Wire.writes[1];
  for (int i = 0; i < 11; ++i) { Serial.send("status\n"); step(100); }
  assert(Serial.output.find("Sauce scale=in use") != std::string::npos);
  assert(!nano::g_dose && Wire.writes[1] == writes && starts == before);
  step(150);
  Wire.corrupt = true; Serial.send("status\n"); step(10); Wire.corrupt = false;
  assert(Serial.output.find("Sauce scale=invalid reply") != std::string::npos);
  Wire.timeout = true; Serial.send("status\n"); step(10); Wire.timeout = false;
  assert(Serial.output.find("Sauce scale=bus timeout") != std::string::npos);
  nano::failSensor(); Serial.send("status\n"); step(10);
  assert(Serial.output.find("Sauce scale=sensor fault") != std::string::npos);
  Wire.address = 0x2A;
  Serial.send("dispense sauce4 100 90 98 20\n"); step(50);
  assert(Serial.output.find("ScaleFault | Sauce scale tare request failed") != std::string::npos);
  assert(!Wire.writes[0] && starts == before && !nano::g_dose);
  Serial.send("status\n"); step(10);
  assert(Serial.output.find("Sauce scale=no reply | Milk scale=sensor fault") != std::string::npos);
  assert(controller.fault() == ScaleFault && !Wire.writes[0]);
  clear();
  const unsigned sauceReads = Wire.reads[1], sauceWrites = Wire.writes[1];
  Serial.send("dispense milk1 100 90 98 20\n"); step(1000);
  assert(pins[33] && nano::g_dose && Wire.writes[0] == 1);
  nano::grams = 10; step(200);  // The reversed calibration above makes this −10 g.
  assert(pins[33] && nano::g_flags == scale_v2::Valid);
  checkReading(0, " 00", true);
  assert(Wire.reads[1] == sauceReads && Wire.writes[1] == sauceWrites);
  Serial.send("abort\n"); step(50); clear();
  // Only the Milk Nano is connected. A preloaded cup must be tared on
  // that same Nano for each sauce, with the original motor still selected.
  for (int i = 1; i <= 3; ++i) {
    const unsigned milkWrites = Wire.writes[0];
    nano::grams = -150; step(200);  // Reversed calibration from the test above.
    Serial.send("dispense Sauce" + std::to_string(i) + " 100 90 98 20\n");
    step(100);
    assert(controller.phase() == Phase::Taring && nano::g_dose && !pins[i+1]);
    assert(Serial.output.find("[event] TARING | Milk scale | motor=Sauce" +
                              std::to_string(i) + " |") != std::string::npos);
    step(1000);
    assert(pins[i+1] && Wire.writes[0] == milkWrites + 1);
    nano::grams = -250; step(1000);
    assert(!pins[i+1] && !controller.busy() && !controller.fault());
    assert(!nano::g_dose && Wire.writes[0] == milkWrites + 2);
    assert(Wire.reads[1] == sauceReads && Wire.writes[1] == sauceWrites);
    clear();
  }
  Wire.address = 0x2B;
  // No fallback to Sauce when the Milk scale is missing.
  const unsigned previousStarts = starts;
  Serial.send("dispense Sauce3 100 90 98 20\n"); step(100);
  assert(controller.fault() == ScaleFault && starts == previousStarts && !nano::g_dose);
  assert(Wire.reads[1] == sauceReads && Wire.writes[1] == sauceWrites);
  assert(Serial.output.find("[event] FAULT ScaleFault | Milk scale tare request failed | motor=Sauce3") != std::string::npos);
  clear();
  // RS-485 completion bit stuck low. Release DE, stop and service a waiting USB abort.
  Serial.send("rinse 5\n"); step(180); assert(pins[49]);
  transmitting = true; txStarted = now; UCSR1A = 0; pins[17] = true;
  Serial.send("abort\n"); step(90);
  assert(!pins[49] && !pins[17] && !transmitting && !Serial.available());
  assert(controller.fault() == LinkFault);
  puts("PASS: integrated Mega/Nano GPIO, Wire, HX711, button, calibration and serial faults");
}
