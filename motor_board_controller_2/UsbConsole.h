#pragma once
#include "Protocol.h"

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
  uint32_t lineStarted_ = 0;
  bool receiving_ = false;
  void expireLine();
  bool lineReady_ = false, executed_ = false;
  uint16_t pendingResult_[11] = {};
  ScaleState pendingScales_[2] = {};
  ScaleIssue pendingIssue_ = ScaleIssue::None;
  bool priorScaleFault_ = false;
  char output_[640] = {};
  size_t length_ = 0, sent_ = 0;
  bool sync_ = false, pendingHigh_ = false, pendingWeight_ = false;
  bool pendingExtraLow_ = false;
  void append(const char* format, ...);
  void eventNotice();
  void appendMotor(uint16_t channel);
  void appendMeasurement(uint16_t weight, uint16_t elapsed, bool overload);
  void operatorReply(const Command& command, const char* name, const char* prefix);
  void machineReply(const char* name, const char* acknowledgement, const char* prefix);
};
}  // namespace mbc2
