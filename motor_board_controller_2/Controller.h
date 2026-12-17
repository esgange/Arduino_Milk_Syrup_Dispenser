#pragma once
#include "BoardConfig.h"
#include "ScaleProtocol.h"

namespace mbc2 {
enum Error : uint16_t {
  None = 0, Busy = 1, MotorFault = 2, LeakFault = 3, ScaleFault = 4,
  Timeout = 5, BadArgs = 6, InvalidCommand = 7, Aborted = 8,
  HardwareLocked = 9, NotReady = 10, SequenceError = 11, LinkFault = 12, Interrupted = 13,
  OverLoad = 14
};
enum Opcode : uint16_t { Status = 1, Clear = 2, Abort = 3, Beep = 4,
                         Dispense = 10, Rinse = 11, Trigger = 12, DispenseTenths = 13 };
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
  uint16_t timeoutX10 = 0;  // Dispense timeout before the one LOW extension, in tenths.
  uint16_t durationX10 = 0;
  uint16_t flags = 0;
};
struct Inputs { bool motorFault; bool leak1; bool leak2; };
struct ScaleSample {
  uint16_t weightX10, dose, number;
  uint8_t flags;
};
enum class ScaleState : uint8_t {
  Unchecked, Online, NoReply, InvalidReply, BusTimeout, SensorFault, InUse,
  Waiting, Taring, Ready
};
enum class ScaleIssue : uint8_t {
  None, TareRequest, TareTimeout, Read, DoseMismatch, Measurement, Stale, PreStartCutoff,
  NoReply, InvalidReply, BusTimeout, SensorFailure
};

// Capture transitions at their source, including those that happen while a
// previous serial reply is draining. Formatting belongs to the USB console.
enum class EventKind : uint8_t {
  ManualSpeed, Taring, ZeroRetry, TareReady, Slowdown, Extension, Relay, Running,
  Cutoff, Complete, Fault, StartupFault, Inputs, Modbus, Standby
};
struct Event {
  EventKind kind;
  uint8_t channel, inputs;
  bool high, missed, earlier;
  Error error;
  ScaleIssue issue;
  uint16_t weightX10, elapsedX10, opcode;
};
enum InputMask : uint8_t { MotorInput = 1, Leak1Input = 2, Leak2Input = 4 };
class Hardware {
 public:
  virtual ~Hardware() {}
  virtual uint32_t nowMs() const = 0;
  virtual Inputs inputs() = 0;
  virtual void outputsOff() = 0;
  // Called only after outputsOff and relay settling; channel is 1..23.
  virtual void outputOn(uint8_t channel) = 0;
  virtual void selectRail(bool high) = 0;
  virtual void setBuzzer(bool on) = 0;
  virtual bool armScale(uint8_t scale, uint16_t dose, uint16_t targetX10) = 0;
  virtual void cancelScale(uint8_t scale, uint16_t dose) = 0;
  // Persist only the next ID, never a running command or a fault.
  virtual uint16_t restoreNextId() = 0;
  virtual bool saveNextId(uint16_t nextId) = 0;
  virtual ScaleState readScale(uint8_t scale, ScaleSample& sample) = 0;
};

// One pattern at a time. Never queue sounds after the event has passed.
class Buzzer {
 public:
  explicit Buzzer(Hardware& hw) : hw_(hw) {}
  enum Pulse : uint16_t { Short = 50, Long = 300 };
  void play(uint8_t count, Pulse pulse);
  void stop();
  void service();
  void alarm(Error error);
  bool active() const { return count_ != 0; }
 private:
  Hardware& hw_;
  uint32_t startedAt_ = 0;
  uint8_t count_ = 0;
  Pulse pulse_ = Short;
  bool high_ = false, waitGap_ = false;
  void drive(bool high);
};

class Controller {
 public:
  explicit Controller(Hardware& hardware, bool commissioned = kHardwareCommissioned)
      : hw_(hardware), buzzer_(hardware), commissioned_(commissioned) {}
  void begin();
  void tick(bool allowScaleIo = true);
  void enableEvents(bool enabled);
  bool nextEvent(Event& event);
  Error testBeep();  // Shared USB/RTU test, never a motor start.
  void scaleStatus(ScaleState (&states)[2]);
  ScaleIssue scaleIssue() const { return scaleIssue_; }
  Error execute(const Command& command, bool modbus = false);
  uint16_t nextId() const { return nextId_; }
  uint16_t lastModbusId() const { return lastModbusId_; }
  uint32_t nowMs() const { return hw_.nowMs(); }
  void linkFault() { latch(LinkFault); }
  void result(Error commandError, uint16_t seq, uint16_t registers[11]) const;
  bool busy() const { return phase_ != Phase::Idle && phase_ != Phase::Fault; }
  Phase phase() const { return phase_; }
  Error fault() const { return fault_; }
  uint8_t channel() const { return channel_; }
  uint16_t weight() const { return weight_; }
  bool speedHigh() const { return railHigh_; }
  bool extraLow() const { return extraLow_ && busy() && phase_ != Phase::Finishing; }
  bool manualStartup() const { return startup_; }
  bool hasWeight() const { return started_ && operation_ == Dispense && haveSample_; }
 private:
  Hardware& hw_;
  Buzzer buzzer_;
  const bool commissioned_;
  Phase phase_ = Phase::Idle;
  Error fault_ = None;
  bool motorAnnounced_ = false, leakAnnounced_ = false;
  uint16_t operation_ = 0;
  uint8_t channel_ = 0, scale_ = 0, zeros_ = 0;
  uint16_t weight_ = 0, slowAt_ = 0, stopAt_ = 0;
  bool desiredHigh_ = false, railHigh_ = false, startup_ = false;
  bool healthy_ = false, qualified_ = false, started_ = false;
  struct FaultTimer {
    uint32_t since = 0;
    bool timing = false;
    bool update(bool asserted, uint32_t now, uint32_t debounceMs);
  };
  FaultTimer motorFault_, leak1_, leak2_;
  uint8_t confirmedInputs_ = 0;
  static constexpr uint8_t kEventCount = 16;
  Event events_[kEventCount];
  uint8_t eventHead_ = 0, eventCount_ = 0, earlierCount_ = 0;
  bool eventsEnabled_ = false, eventsMissed_ = false;
  void report(EventKind kind, Error error = None, uint16_t opcode = 0);
  Error executeCommand(const Command& command, bool modbus);
  uint16_t nextId_ = 1, lastModbusId_ = 0, dose_ = 0, sampleNo_ = 0;
  uint8_t sampleFlags_ = 0;
  uint32_t lastFresh_ = 0;
  bool runStarted_ = false, haveSample_ = false, scaleArmed_ = false;
  bool extraLow_ = false;
  bool tareAcknowledged_ = false;
  ScaleIssue scaleIssue_ = ScaleIssue::None;
  bool orphanDose_[2] = {};
  uint32_t orphanSeenAt_[2] = {};
  bool failScale(ScaleIssue issue);
  void cancelStartup();
  void releaseScale();
  bool pollScale(bool& fresh);
  uint32_t bootAt_ = 0, healthySince_ = 0, startedAt_ = 0, phaseAt_ = 0;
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
