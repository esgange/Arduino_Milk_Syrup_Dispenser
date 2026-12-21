#include "UsbConsole.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

namespace mbc2 {
// One shared guide for power-up/reset and the explicit USB help command.
// This is queued text only; it never executes the example commands.
static const char kHelpText[] =
    "Motor Board Controller 2 (115200 baud)\r\n"
    "Manual speed is HIGH from 0.5 to 20 s after reset, then LOW.\r\n"
    "A run, clear, abort or fault ends manual HIGH.\r\n"
    "help | list | status | clear | abort | beep\r\n"
    "<motor> = Sauce1..15 or Milk1..7\r\n"
    "trigger <motor> <seconds> [speed] (LOW, speed=HIGH)\r\n"
    "rinse <seconds> (HIGH, 0.1-600 s)\r\n"
    "dispense <motor> <grams> <slowPct> <softPct> <timeout_s>\r\n"
    "For g, % and s, 20 = 20.0. Events print automatically.\r\n";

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
    case SequenceError: return "SequenceError";
    case LinkFault: return "LinkFault";
    case Interrupted: return "Interrupted";
    case OverLoad: return "OverLoad";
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
// The operator console and the optional software interface share a single
// bounded output buffer. Never wait on the UART while formatting a reply.
void UsbConsole::append(const char* format, ...) {
  va_list args;
  va_start(args, format);
  const size_t room = sizeof(output_) - length_;
  const int n = vsnprintf(output_ + length_, room, format, args);
  va_end(args);
  if (n > 0) length_ += size_t(n) < room ? size_t(n) : room - 1;
}

static const char* scaleStateName(ScaleState state, bool machine = false) {
  switch (state) {
    case ScaleState::Online: return "online";
    case ScaleState::NoReply: return machine ? "no_reply" : "no reply";
    case ScaleState::InvalidReply: return machine ? "invalid_reply" : "invalid reply";
    case ScaleState::BusTimeout: return machine ? "bus_timeout" : "bus timeout";
    case ScaleState::SensorFault: return machine ? "sensor_fault" : "sensor fault";
    case ScaleState::InUse: return machine ? "in_use" : "in use";
    case ScaleState::Waiting: return "waiting";
    case ScaleState::Taring: return "taring";
    case ScaleState::Ready: return "ready";
    default: return machine ? "unchecked" : "not checked";
  }
}

static const char* scaleIssueName(ScaleIssue issue) {
  switch (issue) {
    case ScaleIssue::TareRequest: return "tare request failed";
    case ScaleIssue::TareTimeout: return "tare timed out";
    case ScaleIssue::Read: return "read failed";
    case ScaleIssue::NoReply: return "no reply";
    case ScaleIssue::InvalidReply: return "invalid reply";
    case ScaleIssue::BusTimeout: return "bus timeout";
    case ScaleIssue::SensorFailure: return "sensor fault";
    case ScaleIssue::DoseMismatch: return "wrong dose ID";
    case ScaleIssue::Measurement: return "invalid measurement";
    case ScaleIssue::Stale: return "stale reading";
    case ScaleIssue::PreStartCutoff: return "cutoff reached before motor start";
    default: return "fault";
  }
}

void UsbConsole::machineReply(const char* name, const char* ack, const char* prefix) {
  const uint16_t* r = pendingResult_;
  append("%skind=reply cmd=%s ack=%s usb=2 %src=%u error=%u error_name=%s "
         "status=%u phase=%u phase_name=%s channel=%u scale=%u "
         "weight_x10=%u elapsed_x10=%u ",
         prefix, name, ack, sync_ ? "prefix=@ " : "", r[0], r[1], errorName(r[1]),
         r[2], r[7], phaseName(r[7]), r[8], r[6], r[4], r[5]);
  if (!strcmp(name, "status"))
    append("sauce_scale=%s milk_scale=%s ", scaleStateName(pendingScales_[1], true),
           scaleStateName(pendingScales_[0], true));
  append("commissioned=%u\r\n", r[10]);
}

void UsbConsole::begin() {
  static_assert(sizeof(kHelpText) + 200 <= sizeof(output_), "USB help needs more space");
  length_ = sent_ = 0;
  controller_.enableEvents(true);
  append("%s", kHelpText);
  if (controller_.fault() != None)
    append("Boot | FAULT %s | Manual HIGH blocked\r\n", errorName(controller_.fault()));
  else if (!controller_.manualStartup())
    append("Boot | IDLE | Motor commands locked\r\n");
  else
    append("Boot | IDLE\r\n");
}

void UsbConsole::appendMotor(uint16_t channel) {
  if (channel == 23) append("Rinser");
  else if (channel <= kSauceCount) append("Sauce%u", channel);
  else append("Milk%u", unsigned(channel - kSauceCount));
}

void UsbConsole::appendMeasurement(uint16_t weight, uint16_t elapsed, bool overload) {
  if (overload) append(" | weight>999.0 g");
  else if (weight != UINT16_MAX) append(" | weight=%u.%u g", weight / 10U, weight % 10U);
  append(" | elapsed=%u.%u s", elapsed / 10U, elapsed % 10U);
}

void UsbConsole::eventNotice() {
  Event e;
  if (hasOutput() || !controller_.nextEvent(e)) return;
  length_ = sent_ = 0;
  if (e.missed) append("[event] Earlier events dropped | check status\r\n");
  if (e.earlier) append("[event] Earlier | ");
  const char* speed = e.high ? "HIGH" : "LOW";
  if (e.kind == EventKind::ManualSpeed) {
    append("Manual speed=%s\r\n", speed);
    return;
  }
  if (!e.earlier) append("[event] ");
  switch (e.kind) {
    case EventKind::Taring:
      append("TARING | %s scale", scaleForChannel(e.channel) == 1 ? "Milk" : "Sauce");
      break;
    case EventKind::ZeroRetry: append("Checking zero again"); break;
    case EventKind::TareReady: append("Tare ready"); break;
    case EventKind::Slowdown: append("Motor off | switching to LOW"); break;
    case EventKind::Extension: append("Timeout extension | up to %u s LOW",
                                     unsigned(kDispenseExtraLowMs / 1000)); break;
    case EventKind::Relay: append("Relay settling | speed=%s", speed); break;
    case EventKind::Running: append("RUNNING | speed=%s", speed); break;
    case EventKind::Cutoff: append("Cutoff | motor off | settling"); break;
    case EventKind::Complete: append("Completed | IDLE"); break;
    case EventKind::StartupFault:
    case EventKind::Fault:
      append("FAULT %s", errorName(e.error));
      if (e.kind == EventKind::StartupFault) append(" | Manual HIGH blocked");
      if (e.error == ScaleFault || e.error == OverLoad) {
        append(" | %s scale", scaleForChannel(e.channel) == 1 ? "Milk" : "Sauce");
        if (e.error == ScaleFault) append(" %s", scaleIssueName(e.issue));
      }
      break;
    case EventKind::Inputs:
      append("%s | latched=%s", e.inputs ? "Alarm inputs changed" : "Alarm inputs inactive",
             errorName(e.error));
      break;
    case EventKind::Modbus:
      append("Modbus %s", commandName(e.opcode));
      if (e.opcode == Abort) append(" | FAULT %s", errorName(e.error));
      else if (e.error != None) append(" rejected | %s", errorName(e.error));
      else append(e.opcode == Clear ? " | IDLE" : " accepted");
      break;
    case EventKind::Standby: append("Standby speed=LOW"); break;
    case EventKind::ManualSpeed: break;
  }
  if (e.kind == EventKind::Inputs || e.kind == EventKind::Fault || e.kind == EventKind::StartupFault) {
    if (e.inputs & MotorInput) append(" | motor fault input");
    if (e.inputs & Leak1Input) append(" | leak sensor 1");
    if (e.inputs & Leak2Input) append(" | leak sensor 2");
  }
  if (e.channel && (e.kind != EventKind::Modbus || e.error == None)) {
    append(" | motor=");
    appendMotor(e.channel);
    if (e.kind != EventKind::Modbus) appendMeasurement(e.weightX10, e.elapsedX10, e.error == OverLoad);
  }
  append("\r\n");
}

void UsbConsole::operatorReply(const Command& c, const char* name, const char* prefix) {
  const uint16_t* r = pendingResult_;
  const Error error = static_cast<Error>(r[1]);
  const Phase phase = static_cast<Phase>(r[7]);
  if (*prefix) {
    append("%s", prefix);
    return;
  }
  if (error == BadArgs && !strcmp(name, "invalid")) {
    append("Invalid command. Type help.\r\n");
    return;
  }
  if (c.opcode != Status && c.opcode != Abort && error != None) {
    append("%s rejected | %s", name, errorName(error));
    if (error == ScaleFault)
      append(" | %s scale %s%s", r[6] == 2 ? "Sauce" : "Milk",
             scaleIssueName(pendingIssue_), priorScaleFault_ ? " (latched)" : "");
    else if (error == OverLoad)
      append(" | %s scale >999.0 g (latched)", r[6] == 2 ? "Sauce" : "Milk");
    append("\r\n");
    return;
  }
  if (c.opcode == Clear) {
    append("Cleared | IDLE\r\n");
    return;
  }

  const bool start = c.opcode != Status && c.opcode != Abort;
  if (start) append("%s accepted", name);
  else if (error != None) {
    append("FAULT %s", errorName(error));
    if (error == ScaleFault) append(" | %s", scaleIssueName(pendingIssue_));
  }
  else {
    const char* state = "STARTING";
    switch (phase) {
      case Phase::Idle: state = "IDLE"; break;
      case Phase::Taring: state = "TARING"; break;
      case Phase::Running: state = "RUNNING"; break;
      case Phase::Finishing: state = "FINISHING"; break;
      case Phase::DeadTime: case Phase::RelaySettle: state = "WAITING"; break;
      case Phase::Fault: state = "FAULT"; break;
    }
    append("%s | speed=%s", state, pendingHigh_ ? "HIGH" : "LOW");
    if (pendingExtraLow_) append(" | timeout extension");
    if (!r[10]) append(" | locked");
  }
  if (r[8] && c.opcode != Rinse) {
    append(phase == Phase::Idle ? " | last=" : " | motor=");
    appendMotor(r[8]);
  }
  // The controller stores tenths. Render fixed-point decimals without AVR float printf.
  if (c.opcode == Dispense)
    append(" | target=%u.%u g | timeout=%u.%u s", c.targetX10 / 10U, c.targetX10 % 10U,
           c.timeoutX10 / 10U, c.timeoutX10 % 10U);
  else if (start) {
    append(" | duration=%u.%u s", c.durationX10 / 10U, c.durationX10 % 10U);
    if (c.opcode == Trigger) append(" | speed=%s", c.flags ? "HIGH" : "LOW");
  } else if (r[8]) {
    appendMeasurement(pendingWeight_ ? r[4] : UINT16_MAX, r[5], error == OverLoad);
  }
  if (c.opcode == Status)
    append(" | Sauce scale=%s | Milk scale=%s", scaleStateName(pendingScales_[1]),
           scaleStateName(pendingScales_[0]));
  append("\r\n");
}

void UsbConsole::expireLine() {
  if (receiving_ && controller_.nowMs() - lineStarted_ >= kUsbLineDeadlineMs)
    line_.feed('\0');  // Discard through the next terminator, including any suffix.
}
void UsbConsole::feed(char byte) {
  if (!canReceive()) return;
  expireLine();
  if (!receiving_ && byte != '\r' && byte != '\n') {
    if (byte == '@') controller_.enableEvents(false);
    receiving_ = true;
    lineStarted_ = controller_.nowMs();
  }
  if (byte == '\x18') {
    sync_ = true;  // CAN invalidates even a partial line.
    controller_.enableEvents(false);
  }
  if (line_.feed(byte)) {
    receiving_ = false;
    lineReady_ = true;
  }
}
void UsbConsole::service() {
  expireLine();
  if (!lineReady_) { eventNotice(); return; }
  const char* line = line_.line();
  const bool machine = sync_ || line[0] == '@';
  if (line[0] == '@') ++line;
  Command command;
  const bool parsed = !line_.invalid() && parseCli(line, command);
  const bool help = !line_.invalid() && singleWord(line, "help");
  const bool list = !line_.invalid() && singleWord(line, "list");
  const bool beep = !line_.invalid() && singleWord(line, "beep");
  // Never wait for TX before ABORT, nor defer a conflicting start until idle.
  if (!executed_) {
    if (!machine && (parsed || help || list || beep)) controller_.enableEvents(true);
    priorScaleFault_ = controller_.fault() == ScaleFault;
    const Error error = help || list ? None : beep ? controller_.testBeep() :
                        parsed ? controller_.execute(command) : BadArgs;
    if (parsed && command.opcode == Status) controller_.scaleStatus(pendingScales_);
    pendingIssue_ = controller_.scaleIssue();
    controller_.result(error, 0, pendingResult_);
    pendingHigh_ = controller_.speedHigh();
    pendingExtraLow_ = controller_.extraLow();
    pendingWeight_ = controller_.hasWeight();
    executed_ = true;
  }
  if (hasOutput()) return;
  length_ = sent_ = 0;
  {
    const char* prefix = "";
    if (help) {
      prefix = kHelpText;
    } else if (list) {
      prefix = "Channels 1-15   Sauce1..Sauce15 (s1..s15)\r\n"
               "Channels 16-22  Milk1..Milk7 (m1..m7)\r\n"
               "Channel 23      Rinser (use rinse)\r\n"
               "Use motor names or aliases for trigger and dispense.\r\n";
    }
    const Error error = static_cast<Error>(pendingResult_[1]);
    const bool start = parsed && (command.opcode == Trigger || command.opcode == Rinse ||
                                 command.opcode == Dispense);
    // ABORT executed. Its error describes the resulting state, not a rejection.
    const bool state = parsed && (command.opcode == Status || command.opcode == Abort);
    const char* ack = state ? "state" :
                      error != None ? "rejected" : start ? "accepted" : "ok";
    const char* name = help ? "help" : list ? "list" : beep ? "beep" :
                       parsed ? commandName(command.opcode) : "invalid";
    if (machine) machineReply(name, ack, prefix);
    else if (beep && error != None) append("beep rejected | %s\r\n", errorName(error));
    else if (beep) append("Buzzer test | 1 short beep\r\n");
    else operatorReply(command, name, prefix);
  }
  line_.reset();
  lineReady_ = executed_ = sync_ = false;
}
}  // namespace mbc2
