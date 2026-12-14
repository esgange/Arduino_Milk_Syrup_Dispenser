#include "UsbConsole.h"
#include <stdio.h>
#include <string.h>

namespace mbc2 {
// One shared guide for power-up/reset and the explicit USB help command.
// This is queued text only; it never executes the example commands.
static const char kHelpText[] =
    "Motor Board Controller 2 - USB debug (115200 baud)\r\n"
    "Motor speed is HIGH for manual use from 0.5 to 20 s after boot\r\n"
    "or until the first command or fault.\r\n"
    "help | list | status | clear | abort\r\n"
    "<motor> = Sauce1..15 or Milk1..7\r\n"
    "trigger <motor> <seconds> [speed] (LOW, speed=HIGH)\r\n"
    "rinse <seconds> (HIGH, 0.1-600 s)\r\n"
    "dispense <motor> <grams> <slowPct> <softPct> <timeout_s>\r\n"
    "One decimal max. Integer timeout. Poll status for completion.\r\n";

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
  if (line_.feed(byte)) {
    receiving_ = false;
    lineReady_ = true;
  }
}
void UsbConsole::service() {
  expireLine();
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
    status(pendingResult_, "reply", help ? "help" : list ? "list" :
           parsed ? commandName(command.opcode) : "invalid", ack, prefix);
  }
  line_.reset();
  lineReady_ = executed_ = false;
}
}  // namespace mbc2
