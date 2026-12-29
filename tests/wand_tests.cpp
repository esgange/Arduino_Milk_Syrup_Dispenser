// Exercise the Nano Every sketch with a simulated clock, GPIO and MAX6675.
#include <Arduino.h>
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>

using __FlashStringHelper = char;

// The wand's USB parser uses Arduino String. Keep the shim local to this sketch.
struct String : std::string {
  using std::string::string;
  using std::string::operator=;
  String() = default;
  String(const std::string& text) : std::string(text) {}
  void trim() {
    erase(find_last_not_of(" \t\r\n") + 1);
    erase(0, find_first_not_of(" \t\r\n"));
  }
  void toLowerCase() {
    std::transform(begin(), end(), begin(), [](unsigned char ch){ return std::tolower(ch); });
  }
  bool startsWith(const char* text) const { return find(text) == 0; }
  int indexOf(char ch, size_t start=0) const {
    size_t pos = find(ch, start);
    return pos == npos ? -1 : int(pos);
  }
  String substring(size_t from, size_t to=npos) const { return substr(from, to-from); }
  float toFloat() const { return std::strtof(c_str(), nullptr); }
};

static int pins[100];
static unsigned actuatorWrites;
static uint16_t thermocouple;
static unsigned bit;
void digitalWrite(int pin, int value) {
  pins[pin] = value;
  if (pin >= 2 && pin <= 8) ++actuatorWrites;
}
int digitalRead(int pin);
#include "../steam_wand_modbusRTU_slave/steam_wand_modbusRTU_slave.ino"

int digitalRead(int pin) {
  assert(pin == TC_SO && pins[TC_CS] == LOW && pins[TC_SCK] == HIGH);
  return (thermocouple >> (15 - bit++ % 16)) & 1;
}

static void advance(uint32_t ms) {
  now += ms;
  loop();
}

static void verifyStandby(SystemStatus status) {
  assert(systemStatus == status && currentMode == MODE_STANDBY);
  assert(!opBusy && activeOp == OP_NONE && !pins[SOLENOID_PIN]);
  assert(motorsEnabled && pins[ENA_PIN] && pins[ENB_PIN]);
  for (int pin : {ENA_PIN, ENB_PIN, M1_IN1, M1_IN2, M2_IN1, M2_IN2})
    assert(pinModes[pin] == OUTPUT);
  assert(!pins[M1_IN1] && pins[M1_IN2]);  // M1 reverse
  assert(pins[M2_IN1] && !pins[M2_IN2]);  // M2 forward
}

static void verifyOff(SystemStatus status) {
  assert(systemStatus == status && currentMode == MODE_OFF);
  assert(!opBusy && activeOp == OP_NONE && !motorsEnabled);
  assert(!pins[SOLENOID_PIN]);
  for (int pin : {ENA_PIN, ENB_PIN, M1_IN1, M1_IN2, M2_IN1, M2_IN2})
    assert(pinModes[pin] == INPUT);
}

static void statusRequest() {
  uint8_t frame[] = {2,0x17,1,0,0,7,0,0,0,2,4,0,1,0,55,0,0};
  const uint16_t crc = mb_crc16(frame, sizeof(frame)-2);
  frame[sizeof(frame)-2] = uint8_t(crc);
  frame[sizeof(frame)-1] = uint8_t(crc >> 8);
  for (auto b : frame) Serial1.input.push_back(b);
  loop();
  advance(3);
  assert(regRead(0x103) == 55 && regRead(0x100) == RC_OK);
}

static void frothRequest(uint16_t timeout) {
  // Function 0x17 writes FROTH, sequence, 65 C and timeout in tenths.
  uint8_t frame[] = {2,0x17,1,0,0,7,0,0,0,4,8,0,11,0,42,2,138,
                     uint8_t(timeout >> 8),uint8_t(timeout),0,0};
  const uint16_t crc = mb_crc16(frame, sizeof(frame)-2);
  frame[sizeof(frame)-2] = uint8_t(crc);
  frame[sizeof(frame)-1] = uint8_t(crc >> 8);
  for (auto b : frame) Serial1.input.push_back(b);
  loop();
  advance(3);
  assert(regRead(0x103) == 42);
}

static void timeoutTest(uint16_t requested, uint16_t effective, uint16_t sensor) {
  executeOpcode(OP_CLEAR, 1);
  thermocouple = sensor;
  advance(220);
  frothRequest(requested);
  assert(regRead(0x100) == RC_OK && regRead(0x102) == SYS_ACTIVE);
  // No more USB or Modbus traffic until well after the deadline.
  advance(effective * 100UL - 1);
  assert(opBusy && currentMode == MODE_FROTH && pins[M2_IN2]);
  advance(1);
  verifyStandby(SYS_TIMEOUT_FAULT);
  advance(89999);
  verifyStandby(SYS_TIMEOUT_FAULT);
  advance(1);
  verifyOff(SYS_TIMEOUT_FAULT);
  advance(90000);
  verifyOff(SYS_TIMEOUT_FAULT);
  executeOpcode(OP_STATUS, 2);
  assert(regRead(0x102) == SYS_TIMEOUT_FAULT && regRead(0x105) == effective);
  assert(regRead(0x106) == (sensor == 4 ? 2 : 3));
  frothRequest(100);
  assert(regRead(0x100) == RC_FAIL && regRead(0x101) == AE_TIMEOUT);
  verifyOff(SYS_TIMEOUT_FAULT);
}

static void idleOffTests() {
  executeOpcode(OP_CLEAR, 10);
  startInitSeconds(20);
  advance(2000);
  verifyStandby(SYS_IDLE);
  const uint32_t finished = now;
  // Frequent USB and real Modbus STATUS requests must not keep standby alive.
  for (unsigned i = 0; i < 89; ++i) {
    Serial.send("status\nhelp\n");
    loop(); loop();
    statusRequest();
    advance(1000);
    verifyStandby(SYS_IDLE);
  }
  advance(uint32_t(finished + 89999 - now));
  regWrite(0x0002, 0);
  executeOpcode(OP_INIT, 11);
  assert(regRead(0x101) == AE_BAD_ARGS);
  executeOpcode(0xffff, 12);
  assert(regRead(0x101) == AE_INVALID_CMD);
  verifyStandby(SYS_IDLE);
  advance(1);
  verifyOff(SYS_OFF);
  const unsigned writesAfterOff = actuatorWrites;
  advance(90000);
  verifyOff(SYS_OFF);
  assert(actuatorWrites == writesAfterOff);  // No repeated automatic OFF action.
  statusRequest();
  assert(regRead(0x102) == SYS_OFF);

  // An accepted command near the old deadline receives its own full cycle
  // and another full 90 seconds of standby after completion.
  Serial.send("init 0.1\n"); loop();
  assert(opBusy);
  advance(100);
  advance(89999);
  regWrite(0x0002, 1);
  executeOpcode(OP_INIT, 13);
  advance(1);
  assert(opBusy && currentMode == MODE_INIT);
  advance(99);
  verifyStandby(SYS_IDLE);
  advance(89999);
  verifyStandby(SYS_IDLE);
  advance(1);
  verifyOff(SYS_OFF);

  // Long INIT/CLEAN commands are activity, even without incoming traffic.
  startInitSeconds(1000);
  advance(90000);
  assert(opBusy && currentMode == MODE_INIT);
  advance(10000);
  verifyStandby(SYS_IDLE);
  startClean(1000, 1, 1);
  advance(90000);
  assert(opBusy && currentMode == MODE_CLEAN && cleanPhase == 0);
  advance(10000);
  assert(opBusy && cleanPhase == 1 && pins[SOLENOID_PIN]);
  advance(100);
  assert(opBusy && cleanPhase == 2 && !pins[SOLENOID_PIN]);
  advance(100);
  verifyStandby(SYS_IDLE);
  advance(90000);
  verifyOff(SYS_OFF);

  // Successful temperature completion also arms automatic OFF.
  thermocouple = 65 * 4 * 8;
  startFroth(650, 900);
  advance(220);
  verifyStandby(SYS_IDLE);
  advance(90000);
  verifyOff(SYS_OFF);

  // The 32-bit clock wraps after about 49.7 days; zero is also a valid origin.
  now = UINT32_MAX - 45000;
  enterStandby();
  systemStatus = SYS_IDLE;
  advance(89999);
  verifyStandby(SYS_IDLE);
  advance(1);
  verifyOff(SYS_OFF);
  now = 0;
  enterStandby();
  systemStatus = SYS_IDLE;
  advance(89999);
  verifyStandby(SYS_IDLE);
  advance(1);
  verifyOff(SYS_OFF);
}

int main() {
  setup();
  verifyOff(SYS_OFF);
  statusRequest();
  assert(regRead(0x102) == SYS_OFF);
  advance(180000);
  verifyOff(SYS_OFF);
  frothRequest(0);
  assert(regRead(0x101) == AE_BAD_ARGS && !opBusy);
  timeoutTest(1, 1, 4);         // Open probe
  timeoutTest(205, 205, 800);   // 25 C, shorter request
  timeoutTest(900, 900, 4);
  timeoutTest(901, 900, 800);
  timeoutTest(1800, 900, 4);
  timeoutTest(65535, 900, 800);

  executeOpcode(OP_CLEAR, 3);
  assert(systemStatus == SYS_IDLE);
  Serial.send("froth 65 180\n");
  loop();
  advance(90000);
  verifyStandby(SYS_TIMEOUT_FAULT);
  executeOpcode(OP_CLEAR, 4);
  Serial.send("froth 65 2.5\n");
  loop();
  advance(2500);
  verifyStandby(SYS_TIMEOUT_FAULT);

  executeOpcode(OP_CLEAR, 5);
  frothRequest(200);
  thermocouple = 65 * 4 * 8;
  advance(220);
  verifyStandby(SYS_IDLE);
  startInitSeconds(20);
  advance(2000);
  verifyStandby(SYS_IDLE);
  startClean(75,40,50);
  advance(7500);
  assert(pins[SOLENOID_PIN]);
  advance(4000);
  advance(5000);
  verifyStandby(SYS_IDLE);

  thermocouple = 4;
  advance(220);
  frothRequest(200);
  executeOpcode(OP_ABORT, 6);
  advance(89999);
  verifyStandby(SYS_ABORTED_FAULT);
  advance(1);
  verifyOff(SYS_ABORTED_FAULT);
  statusRequest();
  assert(regRead(0x102) == SYS_ABORTED_FAULT);
  frothRequest(100);
  assert(regRead(0x101) == AE_ABORTED);
  verifyOff(SYS_ABORTED_FAULT);
  executeOpcode(OP_CLEAR, 7);
  frothRequest(200);
  executeOpcode(OP_OFF, 8);
  advance(90000);
  assert(systemStatus == SYS_OFF && !motorsEnabled && !pins[SOLENOID_PIN]);
  assert(pinModes[ENA_PIN] == INPUT && pinModes[ENB_PIN] == INPUT);
  idleOffTests();
  puts("Wand startup OFF, 90 s idle OFF, rollover, polling, fault and operation checks passed.");
}
