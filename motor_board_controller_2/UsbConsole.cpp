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
    "For g, % and s, 20 = 20.0. Check status for completion.\r\n";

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
  showManual_ = controller_.manualStartup();
  announcedHigh_ = false;
  append("%s", kHelpText);
  if (controller_.fault() != None)
    append("Boot | FAULT %s | Manual HIGH blocked\r\n", errorName(controller_.fault()));
  else if (!showManual_)
    append("Boot | IDLE | Motor commands locked\r\n");
  else
    append("Boot | IDLE\r\n");
}

void UsbConsole::manualNotice() {
  // Two transitions at most, no periodic log. Report the selected speed,
  // not a physical contact measurement. Machine clients get replies only.
  if (!showManual_ || receiving_ || hasOutput()) return;
  if (!controller_.manualStartup()) showManual_ = false;
  const bool high = controller_.speedHigh();
  if (controller_.busy() || (high == announcedHigh_ && controller_.fault() == None)) return;
  length_ = sent_ = 0;
  if (controller_.fault() != None)
    append("FAULT %s | Manual HIGH blocked\r\n", errorName(controller_.fault()));
  else
    append("Manual speed=%s\r\n", high ? "HIGH" : "LOW");
  announcedHigh_ = high;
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
    if (r[8] == 23) append("Rinser");
    else if (r[8] <= kSauceCount) append("Sauce%u", r[8]);
    else append("Milk%u", unsigned(r[8] - kSauceCount));
  }
  // The controller stores tenths. Render fixed-point decimals without AVR float printf.
  if (c.opcode == Dispense)
    append(" | target=%u.%u g | timeout=%u.%u s", c.targetX10 / 10U, c.targetX10 % 10U,
           c.timeoutX10 / 10U, c.timeoutX10 % 10U);
  else if (start) {
    append(" | duration=%u.%u s", c.durationX10 / 10U, c.durationX10 % 10U);
    if (c.opcode == Trigger) append(" | speed=%s", c.flags ? "HIGH" : "LOW");
  } else if (r[8]) {
    if (error == OverLoad) append(" | weight>999.0 g");
    else if (pendingWeight_) append(" | weight=%u.%u g", r[4] / 10U, r[4] % 10U);
    append(" | elapsed=%u.%u s", r[5] / 10U, r[5] % 10U);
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
    receiving_ = true;
    lineStarted_ = controller_.nowMs();
  }
  if (byte == '\x18') sync_ = true;  // CAN invalidates even a partial line.
  if (line_.feed(byte)) {
    receiving_ = false;
    lineReady_ = true;
  }
}
void UsbConsole::service() {
  expireLine();
  if (!lineReady_) { manualNotice(); return; }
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
    priorScaleFault_ = controller_.fault() == ScaleFault;
    const Error error = help || list ? None : beep ? controller_.testBeep() :
                        parsed ? controller_.execute(command) : BadArgs;
    if (parsed && command.opcode == Status) controller_.scaleStatus(pendingScales_);
    pendingIssue_ = controller_.scaleIssue();
    controller_.result(error, 0, pendingResult_);
    pendingHigh_ = controller_.speedHigh();
    pendingExtraLow_ = controller_.extraLow();
    pendingWeight_ = controller_.hasWeight();
    if (machine || !controller_.manualStartup()) showManual_ = false;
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
