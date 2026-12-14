// Motor Board Controller 2 - complete standalone Mega 2560 sketch.
// Generated from the tested modular firmware on 2026-12-14.
// Open this file in Arduino IDE, or paste its entire contents into a new sketch.
// No companion .h/.cpp files are needed. Arduino AVR Boards 1.8.6 required.
// Motor commands are ENABLED. Fault shutdowns, timeouts, and the one-output
// interlock remain active. Boot can select D23 HIGH from 0.5 to 20 s.
// The Mega leaves all motor enables OFF. Manual buttons can run motors.
// Disconnect external motor power before uploading/resetting the board.
// USB Serial Monitor: 115200 baud, New Line. Send status to check:
// usb=2 commissioned=1. Modbus compatibility is retained.
// Maintain the modular sources in motor_board_controller_2/; this is an export.
#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

// ===== BoardConfig.h =====

namespace mbc2 {
// Motor commands enabled at the user's request for supervised testing.
// This software permission is NOT a declaration of electrical qualification.
// Set false to restore the communications-only commissioning lock.
constexpr bool kHardwareCommissioned = true;
// Legacy assumption, NOT a substitute for measuring the relay's NC/NO wiring.
constexpr bool kHighRailRelayLevel = true;
constexpr uint8_t kMotorPins[22] = {
    2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12,
    25, 27, 29, 31, 33, 35, 37, 39, 41, 43, 45};
constexpr uint8_t kSauceCount = 15;
constexpr uint8_t kMilkCount = 7;
static_assert(kSauceCount + kMilkCount == sizeof(kMotorPins) / sizeof(kMotorPins[0]),
              "Each motor channel must have one ingredient");
constexpr uint8_t kRinserPin = 49;
constexpr uint8_t kRelayPin = 23;
constexpr uint8_t kFaultPin = 51;
constexpr uint8_t kRs485DirectionPin = 17;
constexpr uint8_t kStatusPin = 13;
constexpr uint8_t kSlaveId = 1;
constexpr uint32_t kBaud = 19200;
constexpr uint8_t kScaleAddresses[2] = {0x2A, 0x2B};

// Conservative starting values; verify coast/discharge time on the real load.
constexpr uint32_t kMotorOffBeforeRelayMs = 100;
constexpr uint32_t kDispenseSlowdownRestMs = 500;  // HIGH to LOW only, before relay selection.
static_assert(kDispenseSlowdownRestMs >= kMotorOffBeforeRelayMs,
              "Dispense rest must cover the minimum motor-off interval");
constexpr uint32_t kRelaySettleMs = 50;
// A delayed trigger/rinse must not hold the manual rail HIGH indefinitely.
constexpr uint32_t kTimedStartDeadlineMs = 1000;
static_assert(kMotorOffBeforeRelayMs + kRelaySettleMs < kTimedStartDeadlineMs,
              "Timed starts need time for relay sequencing");
constexpr uint32_t kHealthyBeforeClearMs = 500;
// D23 only. The manual motor buttons drive the enables independently of the Mega.
constexpr uint32_t kManualHighEndMs = 20000;
static_assert(kHealthyBeforeClearMs >= kMotorOffBeforeRelayMs &&
              kHealthyBeforeClearMs < kManualHighEndMs, "Invalid startup relay timing");
constexpr uint32_t kScalePollMs = 50;
constexpr uint32_t kScaleReadDeadlineMs = 250;
constexpr uint32_t kTareMinimumMs = 3000;
constexpr uint32_t kTareDeadlineMs = 5000;
constexpr uint16_t kTareToleranceX10 = 2;
constexpr uint8_t kTareZeroSamples = 3;
constexpr uint32_t kFinishSettleMs = 500;
constexpr uint32_t kMaxRunMs = 600000;
constexpr uint16_t kMaxTargetX10 = 9990;
constexpr uint16_t kVersion = 0x0203;

// Channels 1..15 are Sauce, 16..22 are Milk. Only Rinse selects channel 23.
constexpr uint8_t kSauceIdBase = 20;  // Sauce1 = 21
constexpr uint8_t kMilkIdBase = 10;   // Milk1 = 11
inline uint8_t channelFromId(uint16_t id) {
  if (id > kSauceIdBase && id <= kSauceIdBase + kSauceCount)
    return id - kSauceIdBase;
  if (id > kMilkIdBase && id <= kMilkIdBase + kMilkCount)
    return kSauceCount + (id - kMilkIdBase);
  return 0;
}
inline uint16_t idFromChannel(uint8_t ch) {
  if (ch >= 1 && ch <= kSauceCount) return kSauceIdBase + ch;
  if (ch > kSauceCount && ch <= kSauceCount + kMilkCount)
    return kMilkIdBase + (ch - kSauceCount);
  return 0;
}
}  // namespace mbc2

// ===== Controller.h =====

namespace mbc2 {
enum Error : uint16_t {
  None = 0, Busy = 1, MotorFault = 2, LeakFault = 3, ScaleFault = 4,
  Timeout = 5, BadArgs = 6, InvalidCommand = 7, Aborted = 8,
  HardwareLocked = 9, NotReady = 10
};
enum Opcode : uint16_t { Status = 1, Clear = 2, Abort = 3,
                         Dispense = 10, Rinse = 11, Trigger = 12 };
enum class Phase : uint8_t {
  Idle = 0, Taring = 1, DeadTime = 2, RelaySettle = 3,
  Running = 4, Finishing = 5, Fault = 6
};
struct Command {
  uint16_t opcode = Status;
  uint16_t seq = 0;
  uint16_t motorId = 0;
  uint16_t targetX10 = 0;
  uint16_t slowPctX10 = 0;
  uint16_t softPctX10 = 0;
  uint16_t timeoutS = 0;
  uint16_t durationX10 = 0;
  uint16_t flags = 0;
};
struct Inputs { bool motorFault; bool leak; };
struct ScaleSample { uint16_t weightX10; bool hit; };
class Hardware {
 public:
  virtual ~Hardware() {}
  virtual uint32_t nowMs() const = 0;
  virtual Inputs inputs() = 0;
  virtual void outputsOff() = 0;
  // Called only after outputsOff and relay settling; channel is 1..23.
  virtual void outputOn(uint8_t channel) = 0;
  virtual void selectRail(bool high) = 0;
  virtual bool armScale(uint8_t scale, uint16_t targetX10) = 0;
  virtual bool readScale(uint8_t scale, ScaleSample& sample) = 0;
};
class Controller {
 public:
  explicit Controller(Hardware& hardware, bool commissioned = kHardwareCommissioned)
      : hw_(hardware), commissioned_(commissioned) {}
  void begin();
  // USB help/list bypass execute() but still end the manual startup window.
  void cancelStartup();
  void tick(bool allowScaleIo = true);
  Error execute(const Command& command);
  void result(Error commandError, uint16_t seq, uint16_t registers[11]) const;
  bool busy() const { return phase_ != Phase::Idle && phase_ != Phase::Fault; }
  Phase phase() const { return phase_; }
  Error fault() const { return fault_; }
  uint8_t channel() const { return channel_; }
  uint16_t weight() const { return weight_; }
 private:
  Hardware& hw_;
  const bool commissioned_;
  Phase phase_ = Phase::Idle;
  Error fault_ = None;
  uint16_t operation_ = 0;
  uint8_t channel_ = 0, scale_ = 0, zeros_ = 0;
  uint16_t weight_ = 0, slowAt_ = 0, stopAt_ = 0;
  bool desiredHigh_ = false, railHigh_ = false, startup_ = false;
  bool healthy_ = false, started_ = false;
  uint32_t healthySince_ = 0, startedAt_ = 0, phaseAt_ = 0;
  uint32_t motorOffMs_ = 0;
  uint32_t runAt_ = 0, lastPoll_ = 0, limitMs_ = 0, elapsedMs_ = 0;
  void latch(Error error);
  bool checkInputs();
  bool deadline();
  void selectRail(bool high);
  void switchRail(bool high, uint32_t motorOffMs = kMotorOffBeforeRelayMs);
  void finish();
  static Error validate(const Command& command);
};
}  // namespace mbc2

// ===== Protocol.h =====

namespace mbc2 {
uint16_t crc16(const uint8_t* data, size_t size);
// No side effects until the WHOLE CRC-valid request and response bounds validate.
// Returns 0 for another slave, broadcast, bad CRC, or insufficient output space.
size_t processModbus(const uint8_t* data, size_t size, uint8_t* response,
                     size_t capacity, Controller& controller);

class RtuReceiver {
 public:
  static constexpr uint32_t kGapUs = 2100;  // >3.5 characters, 19200 8N1
  void feed(uint8_t byte, uint32_t nowUs);
  bool ready(uint32_t nowUs) const { return pending_ && nowUs - lastUs_ >= kGapUs; }
  bool pending() const { return pending_; }
  size_t length() const { return overflow_ ? 0 : size_; }
  const uint8_t* data() const { return data_; }
  void reset() { size_ = 0; pending_ = overflow_ = false; }
 private:
  uint8_t data_[256] = {};
  size_t size_ = 0;
  uint32_t lastUs_ = 0;
  bool pending_ = false, overflow_ = false;
};

// Complete newline-delimited commands only. Overflow/control bytes discard the
// entire line; CRLF is supported. The caller resets after consuming a line.
class LineReceiver {
 public:
  bool feed(char byte);
  const char* line() const { return data_; }
  bool invalid() const { return invalid_; }
  void reset() { size_ = 0; invalid_ = false; data_[0] = 0; }
 private:
  char data_[120] = {};
  size_t size_ = 0;
  bool invalid_ = false;
};
// Motor names Sauce1..15/s1..15, Milk1..7/m1..7; local numeric selectors
// remain Mega pin numbers, matching the legacy local CLI (not Modbus IDs).
bool parseCli(const char* line, Command& command);
}  // namespace mbc2

// ===== UsbConsole.h =====

namespace mbc2 {
// One reply on the wire and at most one complete input line. Commands execute
// when received, retaining their result until the previous reply is sent.
// This is bounded buffering, not support for pipelined/queued motor commands.
class UsbConsole {
 public:
  explicit UsbConsole(Controller& controller) : controller_(controller) {}
  void begin();
  bool canReceive() const { return !lineReady_; }
  void feed(char byte);
  void service();
  bool hasOutput() const { return sent_ < length_; }
  char outputByte() const { return output_[sent_]; }
  void consumeOutput() { if (hasOutput()) ++sent_; }
 private:
  Controller& controller_;
  LineReceiver line_;
  bool lineReady_ = false, executed_ = false;
  uint16_t pendingResult_[11] = {};
  char output_[640] = {};
  size_t length_ = 0, sent_ = 0;
  void status(const uint16_t regs[11], const char* kind, const char* command,
              const char* acknowledgement, const char* prefix = "");
};
}  // namespace mbc2

// ===== Controller.cpp =====

namespace mbc2 {
void Controller::begin() {
  hw_.outputsOff();
  phase_ = Phase::Idle;
  fault_ = None;
  healthy_ = false;
  started_ = false;
  // setup() has initialized the relay and all motor pins LOW.
  railHigh_ = false;
  startup_ = commissioned_;
  checkInputs();
}

void Controller::selectRail(bool high) {
  if (railHigh_ == high) return;
  hw_.selectRail(high);
  railHigh_ = high;
}

void Controller::cancelStartup() {
  if (!startup_) return;
  startup_ = false;
  selectRail(false);  // No Mega-controlled load has started in this window.
}

void Controller::latch(Error error) {
  cancelStartup();
  hw_.outputsOff();
  // Repeated fault samples must not restart the relay release timer.
  if (busy()) {
    phaseAt_ = hw_.nowMs();
    elapsedMs_ = phaseAt_ - startedAt_;
  }
  phase_ = Phase::Fault;
  if (fault_ == None) fault_ = error;  // Preserve the first fault.
}

bool Controller::checkInputs() {
  const Inputs input = hw_.inputs();
  if (input.motorFault || input.leak) {
    healthy_ = false;
    latch(input.leak ? LeakFault : MotorFault);
    return false;
  }
  if (!healthy_) {
    healthy_ = true;
    healthySince_ = hw_.nowMs();
  }
  return true;
}

Error Controller::validate(const Command& c) {
  switch (c.opcode) {
    case Status: case Clear: case Abort: return None;
    case Dispense:
      if (!channelFromId(c.motorId) || !c.targetX10 || c.targetX10 > kMaxTargetX10 ||
          c.slowPctX10 > 1000 || c.softPctX10 > 1000 ||
          !c.timeoutS || c.timeoutS > kMaxRunMs / 1000) return BadArgs;
      return None;
    case Trigger:
      if (!channelFromId(c.motorId) || (c.flags & ~uint16_t(1))) return BadArgs;
      // fall through
    case Rinse:
      return (!c.durationX10 || c.durationX10 > kMaxRunMs / 100) ? BadArgs : None;
    default: return InvalidCommand;
  }
}

Error Controller::execute(const Command& c) {
  // ABORT must not service a due pending start first, even for a single pulse.
  if (c.opcode == Abort) {
    checkInputs();
    latch(Aborted);
    return fault_;  // Report the latched error immediately, including any earlier fault.
  }
  // Check faults and deadlines first. A command at the qualification boundary
  // must not briefly enable startup HIGH before it takes control.
  tick(!startup_);
  const Error invalid = validate(c);
  if (startup_) {
    // Hand HIGH straight to a timed HIGH run without pulsing the relay LOW.
    if (invalid == None && (c.opcode == Rinse || (c.opcode == Trigger && c.flags == 1)))
      startup_ = false;
    else
      cancelStartup();
  }
  if (invalid != None) return invalid;
  if (c.opcode == Status) return fault_;
  if (c.opcode == Clear) {
    if (busy()) return Busy;  // CLEAR is not a substitute for ABORT.
    if (!healthy_) return fault_;
    if (hw_.nowMs() - healthySince_ < kHealthyBeforeClearMs) return NotReady;
    hw_.outputsOff();
    fault_ = None;
    phase_ = Phase::Idle;
    channel_ = scale_ = 0;
    weight_ = 0;
    started_ = false;
    elapsedMs_ = 0;
    return None;
  }
  if (fault_ != None) return fault_;
  if (busy()) return Busy;
  if (!commissioned_) return HardwareLocked;
  if (!healthy_ || hw_.nowMs() - healthySince_ < kHealthyBeforeClearMs) return NotReady;

  hw_.outputsOff();
  operation_ = c.opcode;
  channel_ = c.opcode == Rinse ? 23 : channelFromId(c.motorId);
  scale_ = c.opcode == Rinse ? 0 : (channel_ <= kSauceCount ? 2 : 1);
  weight_ = 0;
  zeros_ = 0;
  started_ = true;
  elapsedMs_ = 0;
  startedAt_ = phaseAt_ = hw_.nowMs();
  lastPoll_ = startedAt_;
  limitMs_ = c.opcode == Dispense ? uint32_t(c.timeoutS) * 1000 : uint32_t(c.durationX10) * 100;
  if (c.opcode == Dispense) {
    slowAt_ = (uint32_t(c.targetX10) * c.slowPctX10 + 500) / 1000;
    // Preserve the actual legacy viscosity curve (not its erroneous README):
    // offset = max(0, 0.25 - 0.005 * softPct) g, rounded to 0.1 g.
    const uint16_t offset = c.softPctX10 < 500 ? (500 - c.softPctX10 + 100) / 200 : 0;
    stopAt_ = c.targetX10 > offset ? c.targetX10 - offset : 1;
    phase_ = Phase::Taring;
    if (!hw_.armScale(scale_, c.targetX10)) { latch(ScaleFault); return fault_; }
    // A bounded I2C call may advance time or coincide with a physical fault.
    if (!checkInputs() || deadline()) return fault_;
  } else {
    switchRail(c.opcode == Rinse || (c.flags & 1));
  }
  return None;
}

bool Controller::deadline() {
  const uint32_t now = hw_.nowMs();
  if (operation_ == Dispense && now - startedAt_ >= limitMs_) {
    latch(Timeout);
    return true;
  }
  if (operation_ == Dispense &&
      ((phase_ == Phase::Taring && now - startedAt_ >= kTareDeadlineMs) ||
       (phase_ != Phase::Taring && now - lastPoll_ >= kScaleReadDeadlineMs))) {
    latch(ScaleFault);
    return true;
  }
  if (operation_ != Dispense) {
    if (phase_ != Phase::Running && now - startedAt_ >= kTimedStartDeadlineMs) {
      latch(Timeout);
      return true;
    }
    if (phase_ == Phase::Running && now - runAt_ >= limitMs_) {
      finish();
      return true;
    }
  }
  return false;
}

void Controller::switchRail(bool high, uint32_t motorOffMs) {
  hw_.outputsOff();
  desiredHigh_ = high;
  motorOffMs_ = motorOffMs;
  phase_ = Phase::DeadTime;
  phaseAt_ = hw_.nowMs();
}

void Controller::finish() {
  hw_.outputsOff();
  phaseAt_ = hw_.nowMs();
  elapsedMs_ = phaseAt_ - startedAt_;
  phase_ = Phase::Idle;
}

void Controller::tick(bool allowScaleIo) {
  checkInputs();
  if (startup_) {
    // Any unhealthy sample cancels startup permanently, so healthySince_ is
    // still the boot timestamp. Expiry also runs during serial transmission.
    const uint32_t age = hw_.nowMs() - healthySince_;
    if (age >= kManualHighEndMs) cancelStartup();
    else if (allowScaleIo && age >= kHealthyBeforeClearMs) selectRail(true);
    return;
  }
  // Return manual controls to LOW after a commanded HIGH run. Never override
  // the normal relay sequencing of a start or the 500 ms dispensing rest.
  if ((!busy() || phase_ == Phase::Taring) && railHigh_ &&
      hw_.nowMs() - phaseAt_ >= kMotorOffBeforeRelayMs) selectRail(false);
  if (!busy()) return;
  if (deadline()) return;
  // During RS-485 transmission service shutdowns, but defer I2C and starts.
  if (!allowScaleIo) return;
  uint32_t now = hw_.nowMs();

  if (operation_ == Dispense) {
    if (phase_ == Phase::Taring && now - startedAt_ >= kTareDeadlineMs) {
      latch(ScaleFault);
      return;
    }
    if (phase_ == Phase::Taring && now - startedAt_ < kTareMinimumMs) return;
    if (now - lastPoll_ >= kScalePollMs) {
      ScaleSample sample = {};
      const bool ok = hw_.readScale(scale_, sample);
      now = hw_.nowMs();
      lastPoll_ = now;
      if (!ok || sample.weightX10 > kMaxTargetX10) { latch(ScaleFault); return; }
      if (!checkInputs() || deadline()) return;
      weight_ = sample.weightX10;
      if (phase_ == Phase::Taring) {
        zeros_ = weight_ <= kTareToleranceX10 && weight_ < stopAt_ && !sample.hit ? zeros_ + 1 : 0;
        if (zeros_ >= kTareZeroSamples) switchRail(slowAt_ != 0);
        return;
      }
      // Check weight in EVERY post-tare phase, including relay dead time.
      if (phase_ != Phase::Finishing && (sample.hit || weight_ >= stopAt_)) {
        hw_.outputsOff();
        phase_ = Phase::Finishing;
        phaseAt_ = now;
      } else if (phase_ == Phase::Running && desiredHigh_ && weight_ >= slowAt_) {
        // Keep polling the scale and checking stops while the motor coasts.
        switchRail(false, kDispenseSlowdownRestMs);
      }
    }
  }

  now = hw_.nowMs();
  switch (phase_) {
    case Phase::DeadTime:
      if (now - phaseAt_ >= motorOffMs_) {
        selectRail(desiredHigh_);
        phase_ = Phase::RelaySettle;
        phaseAt_ = now;
      }
      break;
    case Phase::RelaySettle:
      if (now - phaseAt_ >= kRelaySettleMs) {
        // No start is possible after an I2C/input/deadline failure above.
        hw_.outputOn(channel_);
        phase_ = Phase::Running;
        runAt_ = now;
      }
      break;
    case Phase::Finishing:
      if (now - phaseAt_ >= kFinishSettleMs) finish();
      break;
    default: break;
  }
}

void Controller::result(Error commandError, uint16_t seq, uint16_t regs[11]) const {
  for (uint8_t i = 0; i < 11; ++i) regs[i] = 0;
  regs[0] = commandError == None ? 0 : 1;
  regs[1] = commandError;
  switch (fault_) {
    case MotorFault: regs[2] = 2; break;
    case LeakFault: regs[2] = 3; break;
    case ScaleFault: regs[2] = 4; break;
    case Timeout: regs[2] = 5; break;
    case Aborted: regs[2] = 6; break;
    default: regs[2] = busy() ? 1 : 0; break;
  }
  regs[3] = seq;
  regs[4] = weight_;
  const uint32_t elapsed = busy() ? hw_.nowMs() - startedAt_ : elapsedMs_;
  regs[5] = started_ ? static_cast<uint16_t>(elapsed / 100 > 65535 ? 65535 : elapsed / 100) : 0;
  regs[6] = scale_;
  regs[7] = static_cast<uint16_t>(phase_);
  regs[8] = channel_;
  regs[9] = kVersion;
  regs[10] = commissioned_ ? 1 : 0;
}
}  // namespace mbc2

// ===== Protocol.cpp =====

namespace mbc2 {
uint16_t crc16(const uint8_t* data, size_t size) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; ++j) crc = (crc >> 1) ^ ((crc & 1) ? 0xA001 : 0);
  }
  return crc;
}
static uint16_t word(const uint8_t* data) {
  return (uint16_t(data[0]) << 8) | data[1];
}
static size_t appendCrc(uint8_t* response, size_t n) {
  const uint16_t crc = crc16(response, n);
  response[n++] = crc & 0xFF;
  response[n++] = crc >> 8;
  return n;
}
static size_t exception(uint8_t* response, uint8_t function, uint8_t code) {
  response[0] = kSlaveId;
  response[1] = function | 0x80;
  response[2] = code;
  return appendCrc(response, 3);
}
size_t processModbus(const uint8_t* data, size_t size, uint8_t* response,
                     size_t capacity, Controller& controller) {
  if (size < 4 || size > 256 || capacity < 5 || data[0] != kSlaveId) return 0;
  const uint16_t received = data[size - 2] | (uint16_t(data[size - 1]) << 8);
  if (crc16(data, size - 2) != received) return 0;
  if (data[1] != 0x17) return exception(response, data[1], 1);
  if (size < 13) return exception(response, data[1], 3);
  const uint16_t readStart = word(data + 2), readQty = word(data + 4);
  const uint16_t writeStart = word(data + 6), writeQty = word(data + 8);
  if (!readQty || readQty > 11 || writeQty < 2 || writeQty > 7 ||
      data[10] != 2 * writeQty || size != size_t(13 + 2 * writeQty))
    return exception(response, data[1], 3);
  if (readStart < 0x100 || uint32_t(readStart) + readQty > 0x10B || writeStart != 0)
    return exception(response, data[1], 2);
  if (capacity < size_t(5 + 2 * readQty)) return 0;

  Command c;
  c.opcode = word(data + 11);
  c.seq = word(data + 13);
  uint16_t expected = 2;
  switch (c.opcode) {
    case Dispense: expected = 7; break;
    case Rinse: expected = 3; break;
    case Trigger: expected = 5; break;
    default: break;
  }
  if (writeQty != expected) return exception(response, data[1], 3);
  if (c.opcode == Dispense) {
    c.motorId = word(data + 15);
    c.targetX10 = word(data + 17);
    c.slowPctX10 = word(data + 19);
    c.softPctX10 = word(data + 21);
    c.timeoutS = word(data + 23);
  } else if (c.opcode == Trigger) {
    c.motorId = word(data + 15);
    c.durationX10 = word(data + 17);
    c.flags = word(data + 19);
  } else if (c.opcode == Rinse) {
    c.durationX10 = word(data + 15);
  }
  const Error error = controller.execute(c);
  uint16_t regs[11];
  controller.result(error, c.seq, regs);
  response[0] = kSlaveId;
  response[1] = 0x17;
  response[2] = readQty * 2;
  size_t n = 3;
  for (uint16_t i = 0; i < readQty; ++i) {
    const uint16_t value = regs[readStart - 0x100 + i];
    response[n++] = value >> 8;
    response[n++] = value & 0xFF;
  }
  return appendCrc(response, n);
}

void RtuReceiver::feed(uint8_t byte, uint32_t nowUs) {
  lastUs_ = nowUs;
  pending_ = true;
  if (size_ == sizeof(data_)) overflow_ = true;
  if (!overflow_) data_[size_++] = byte;
}

bool LineReceiver::feed(char byte) {
  if (byte == '\r' || byte == '\n') return size_ != 0 || invalid_;
  if ((byte < 32 && byte != '\t') || byte > 126 || size_ == sizeof(data_) - 1) {
    invalid_ = true;
  } else if (!invalid_) {
    data_[size_++] = byte;
    data_[size_] = 0;
  }
  return false;
}

static bool equal(const char* a, const char* b) {
  while (*a && *b) {
    const char lower = *a >= 'A' && *a <= 'Z' ? *a + ('a' - 'A') : *a;
    if (lower != *b) return false;
    ++a; ++b;
  }
  return !*a && !*b;
}
static bool number(const char* text, bool decimal, uint16_t& result) {
  // Deliberately no atof/toInt: no signs, NaN, exponent, suffix or truncation.
  if (*text < '0' || *text > '9') return false;
  uint32_t whole = 0;
  while (*text >= '0' && *text <= '9') {
    whole = whole * 10 + (*text++ - '0');
    if (whole > 65535) return false;
  }
  uint8_t fraction = 0;
  if (decimal && *text == '.') {
    ++text;
    if (*text < '0' || *text > '9') return false;
    fraction = *text++ - '0';
  }
  if (*text) return false;
  const uint32_t value = decimal ? whole * 10 + fraction : whole;
  if (value > 65535) return false;
  result = static_cast<uint16_t>(value);
  return true;
}
static uint16_t motor(const char* text) {
  char lower[16];
  const size_t len = strlen(text);
  if (len >= sizeof(lower)) return 0;
  for (size_t i = 0; i <= len; ++i)
    lower[i] = text[i] >= 'A' && text[i] <= 'Z' ? text[i] + ('a' - 'A') : text[i];
  const char* digits = lower;
  uint8_t group = 0;
  if (strncmp(lower, "milk", 4) == 0) { digits += 4; group = 1; }
  else if (*lower == 'm') { ++digits; group = 1; }
  else if (strncmp(lower, "sauce", 5) == 0) { digits += 5; group = 2; }
  else if (*lower == 's') { ++digits; group = 2; }
  uint16_t n;
  if (!number(digits, false, n)) return 0;
  if (group == 1) return n >= 1 && n <= kMilkCount ? kMilkIdBase + n : 0;
  if (group == 2) return n >= 1 && n <= kSauceCount ? kSauceIdBase + n : 0;
  for (uint8_t i = 0; i < 22; ++i) if (kMotorPins[i] == n) return idFromChannel(i + 1);
  return 0;
}
bool parseCli(const char* line, Command& c) {
  char buffer[120];
  const size_t size = strlen(line);
  if (size >= sizeof(buffer)) return false;
  memcpy(buffer, line, size + 1);
  char* tokens[7];
  uint8_t count = 0;
  char* p = buffer;
  while (*p) {
    while (*p == ' ' || *p == '\t') ++p;
    if (!*p) break;
    if (count == 7) return false;
    tokens[count++] = p;
    while (*p && *p != ' ' && *p != '\t') ++p;
    if (*p) *p++ = 0;
  }
  if (!count) return false;
  c = Command();
  if (equal(tokens[0], "status")) c.opcode = Status;
  else if (equal(tokens[0], "clear")) c.opcode = Clear;
  else if (equal(tokens[0], "abort")) c.opcode = Abort;
  else if (equal(tokens[0], "rinse")) {
    c.opcode = Rinse;
    return count == 2 && number(tokens[1], true, c.durationX10);
  } else if (equal(tokens[0], "trigger")) {
    c.opcode = Trigger;
    if (count != 3 && count != 4) return false;
    c.motorId = motor(tokens[1]);
    if (!c.motorId || !number(tokens[2], true, c.durationX10)) return false;
    if (count == 4) {
      if (!equal(tokens[3], "s") && !equal(tokens[3], "speed")) return false;
      c.flags = 1;
    }
    return true;
  } else if (equal(tokens[0], "dispense")) {
    c.opcode = Dispense;
    if (count != 6) return false;
    c.motorId = motor(tokens[1]);
    return c.motorId && number(tokens[2], true, c.targetX10) &&
        number(tokens[3], true, c.slowPctX10) && number(tokens[4], true, c.softPctX10) &&
        number(tokens[5], false, c.timeoutS);
  } else return false;
  return count == 1;
}
}  // namespace mbc2

// ===== UsbConsole.cpp =====

namespace mbc2 {
// One shared guide for power-up/reset and the explicit USB help command.
// This is queued text only; it never executes the example commands.
static const char kHelpText[] =
    "Motor Board Controller 2 - USB debug (115200 baud)\r\n"
    "D23 HIGH at boot 0.5-20s until a command or fault.\r\n"
    "help | list | status | clear | abort\r\n"
    "Channels 1..15 Sauce1..15, 16..22 Milk1..7, 23 Rinser. Numbers are Mega pins.\r\n"
    "trigger <motor> <seconds> [speed] (LOW; speed=HIGH)\r\n"
    "rinse <seconds> (HIGH; 0.1..600 s)\r\n"
    "dispense <motor> <grams> <slowPct> <softPct> <timeout_s>\r\n"
    "One decimal; timeout integer. Accepted != completed; poll status.\r\n";

static const char* commandName(uint16_t opcode) {
  switch (opcode) {
    case Status: return "status";
    case Clear: return "clear";
    case Abort: return "abort";
    case Trigger: return "trigger";
    case Rinse: return "rinse";
    case Dispense: return "dispense";
    default: return "invalid";
  }
}
static const char* errorName(uint16_t error) {
  switch (error) {
    case None: return "None";
    case Busy: return "Busy";
    case MotorFault: return "MotorFault";
    case LeakFault: return "LeakFault";
    case ScaleFault: return "ScaleFault";
    case Timeout: return "Timeout";
    case BadArgs: return "BadArgs";
    case InvalidCommand: return "InvalidCommand";
    case Aborted: return "Aborted";
    case HardwareLocked: return "HardwareLocked";
    case NotReady: return "NotReady";
    default: return "Unknown";
  }
}
static const char* phaseName(uint16_t phase) {
  switch (static_cast<Phase>(phase)) {
    case Phase::Idle: return "idle";
    case Phase::Taring: return "taring";
    case Phase::DeadTime: return "motor_off_delay";
    case Phase::RelaySettle: return "relay_settling";
    case Phase::Running: return "running";
    case Phase::Finishing: return "finishing";
    case Phase::Fault: return "fault";
    default: return "unknown";
  }
}
static bool singleWord(const char* text, const char* word) {
  while (*text == ' ' || *text == '\t') ++text;
  while (*word) {
    char ch = *text++;
    if (ch >= 'A' && ch <= 'Z') ch += 'a' - 'A';
    if (ch != *word++) return false;
  }
  while (*text == ' ' || *text == '\t') ++text;
  return !*text;
}
void UsbConsole::status(const uint16_t r[11], const char* kind, const char* command,
                        const char* acknowledgement, const char* prefix) {
  snprintf(output_, sizeof(output_),
           "%skind=%s cmd=%s ack=%s usb=2 rc=%u error=%u error_name=%s "
           "status=%u phase=%u phase_name=%s channel=%u scale=%u "
           "weight_x10=%u elapsed_x10=%u commissioned=%u\r\n",
           prefix, kind, command, acknowledgement, r[0], r[1], errorName(r[1]),
           r[2], r[7], phaseName(r[7]), r[8], r[6], r[4], r[5], r[10]);
  length_ = strlen(output_);
  sent_ = 0;
}
void UsbConsole::begin() {
  // Longest combination of status fields fits in 196 bytes, including CRLF.
  static_assert(sizeof(kHelpText) + 200 <= sizeof(output_), "USB help needs more space");
  uint16_t regs[11];
  controller_.result(controller_.fault(), 0, regs);
  status(regs, "boot", "none", "state", kHelpText);
}
void UsbConsole::feed(char byte) {
  if (canReceive() && line_.feed(byte)) lineReady_ = true;
}
void UsbConsole::service() {
  if (!lineReady_) return;
  Command command;
  const bool parsed = !line_.invalid() && parseCli(line_.line(), command);
  const bool help = !line_.invalid() && singleWord(line_.line(), "help");
  const bool list = !line_.invalid() && singleWord(line_.line(), "list");
  // Never wait for TX before ABORT, nor defer a conflicting start until idle.
  if (!executed_) {
    if (help || list) controller_.cancelStartup();
    const Error error = help || list ? None : parsed ? controller_.execute(command) : BadArgs;
    controller_.result(error, 0, pendingResult_);
    executed_ = true;
  }
  if (hasOutput()) return;
  {
    const char* prefix = "";
    if (help) {
      prefix = kHelpText;
    } else if (list) {
      prefix = "Sauce1..15: D2 D3 D4 D5 D6 D7 D8 D9 D10 D11 D12 D25 D27 D29 D31\r\n"
               "Milk1..7: D33 D35 D37 D39 D41 D43 D45\r\n"
               "Rinser: D49. D47 is unused. Numbers are Mega pins.\r\n";
    }
    const Error error = static_cast<Error>(pendingResult_[1]);
    const bool start = parsed && (command.opcode == Trigger || command.opcode == Rinse ||
                                 command.opcode == Dispense);
    // ABORT executed. Its error describes the resulting state, not a rejection.
    const bool state = parsed && (command.opcode == Status || command.opcode == Abort);
    const char* ack = state ? "state" :
                      error != None ? "rejected" : start ? "accepted" : "ok";
    status(pendingResult_, "reply", help ? "help" : list ? "list" :
           parsed ? commandName(command.opcode) : "invalid", ack, prefix);
  }
  line_.reset();
  lineReady_ = executed_ = false;
}
}  // namespace mbc2

// ===== motor_board_controller_2.ino =====

#if !defined(__AVR_ATmega2560__)
#error "Motor Board Controller 2 requires an Arduino Mega 2560."
#endif
// AVR core 1.8.6 supplies the timeout methods (without WIRE_HAS_TIMEOUT).
// Calling them directly below intentionally fails to build on older Wire APIs.

using namespace mbc2;

class MegaHardware : public Hardware {
 public:
  uint32_t nowMs() const override { return millis(); }
  Inputs inputs() override {
    return {digitalRead(kFaultPin) == LOW,
            digitalRead(A5) == HIGH || digitalRead(A8) == HIGH};
  }
  void outputsOff() override {
    for (uint8_t i = 0; i < 22; ++i) digitalWrite(kMotorPins[i], LOW);
    digitalWrite(kRinserPin, LOW);
  }
  void outputOn(uint8_t channel) override {
    // Defence in depth: the sole output-on path always clears every other load.
    outputsOff();
    if (channel >= 1 && channel <= 22) digitalWrite(kMotorPins[channel - 1], HIGH);
    else if (channel == 23) digitalWrite(kRinserPin, HIGH);
  }
  void selectRail(bool high) override {
    digitalWrite(kRelayPin, high == kHighRailRelayLevel ? HIGH : LOW);
  }
  bool armScale(uint8_t scale, uint16_t target) override {
    if (scale < 1 || scale > 2) return false;
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(kScaleAddresses[scale - 1]);
    Wire.write('R');
    Wire.write(static_cast<uint8_t>(target));
    Wire.write(static_cast<uint8_t>(target >> 8));
    const uint8_t result = Wire.endTransmission();
    return result == 0 && !Wire.getWireTimeoutFlag();
  }
  bool readScale(uint8_t scale, ScaleSample& sample) override {
    if (scale < 1 || scale > 2) return false;
    Wire.clearWireTimeoutFlag();
    const uint8_t count = Wire.requestFrom(kScaleAddresses[scale - 1], uint8_t(3));
    if (count != 3 || Wire.getWireTimeoutFlag()) {
      while (Wire.available()) Wire.read();
      return false;
    }
    const uint8_t hit = Wire.read();
    const uint8_t lo = Wire.read(), hi = Wire.read();
    if (hit > 1) return false;
    sample.hit = hit != 0;
    sample.weightX10 = lo | (uint16_t(hi) << 8);
    return true;
  }
};

MegaHardware hardware;
Controller controller(hardware);
RtuReceiver rtu;
UsbConsole usb(controller);
bool transmitting = false;
uint8_t reply[27];

static void safeOutput(uint8_t pin) {
  digitalWrite(pin, LOW);  // Preload output latch before enabling the driver.
  pinMode(pin, OUTPUT);
}

static void serviceUsbOutput() {
  uint8_t budget = 16;
  while (budget-- && usb.hasOutput() && Serial.availableForWrite()) {
    Serial.write(usb.outputByte());
    usb.consumeOutput();
  }
}

static void handleUsb() {
  uint8_t budget = 16;
  while (budget-- && usb.canReceive() && Serial.available())
    usb.feed(static_cast<char>(Serial.read()));
  usb.service();  // Includes immediate ABORT while a prior reply is draining.
}

static void handleRtu() {
  // Drain a bounded number; a continuous garbage stream cannot starve tick().
  uint8_t budget = 32;
  while (budget-- && Serial1.available()) rtu.feed(Serial1.read(), micros());
  if (!Serial1.available() && rtu.ready(micros())) {
    const size_t length = processModbus(rtu.data(), rtu.length(), reply, sizeof(reply), controller);
    rtu.reset();
    if (length) {
      digitalWrite(kRs485DirectionPin, HIGH);
      // <=27 bytes fits AVR HardwareSerial's 64-byte TX ring. No flush/delay:
      // tick(false) services stops throughout transmission. TXC1 means that
      // the final stop bit has left the UART, not merely that its ring is empty.
      Serial1.write(reply, length);
      transmitting = true;
    }
  }
}

void setup() {
  for (uint8_t i = 0; i < 22; ++i) safeOutput(kMotorPins[i]);
  safeOutput(kRinserPin);
  hardware.selectRail(false);  // Preload the LOW-speed level before enabling D23.
  pinMode(kRelayPin, OUTPUT);
  safeOutput(kRs485DirectionPin);
  safeOutput(kStatusPin);
  safeOutput(A4);  // Buzzer left silent: direct-drive current is not qualified.
  pinMode(kFaultPin, INPUT_PULLUP);
  pinMode(A5, INPUT); pinMode(A8, INPUT);
  safeOutput(A6); safeOutput(A9);
  digitalWrite(A6, HIGH); digitalWrite(A9, HIGH);
  Serial.begin(115200);
  Serial1.begin(kBaud, SERIAL_8N1);
  Wire.begin();
  Wire.setClock(100000);  // Standard-mode for the external CN2/CN3 cable bus.
  Wire.setWireTimeout(5000, true);
  controller.begin();
  usb.begin();
}

void loop() {
  controller.tick(false);
  digitalWrite(kStatusPin, controller.busy() ? HIGH : LOW);
  if (transmitting) {
    if (UCSR1A & _BV(TXC1)) {
      digitalWrite(kRs485DirectionPin, LOW);
      transmitting = false;
    }
    serviceUsbOutput();
    return;
  }
  handleRtu();
  if (!transmitting) handleUsb();  // Consume a queued ABORT before servicing starts.
  if (!transmitting && !rtu.pending()) {
    controller.tick();
  }
  serviceUsbOutput();
}
