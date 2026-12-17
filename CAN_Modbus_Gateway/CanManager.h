#pragma once
#include "Protocol.h"
#include "Log.h"
#include <mcp2515.h>

namespace gw {
class CanManager {
 public:
  explicit CanManager(Log& log) : log_(log), can_(CanCs, SpiClock, &SPI) {}
  void begin();
  void service();
  bool receive(Frame& frame, uint8_t& length);
  void send(const Frame& frame);
  bool online() const { return step_ == Ready; }
  uint32_t overflows = 0, busOff = 0, lost = 0;
 private:
  enum Step : uint8_t { Resetting, Switching, Ready, Offline };
  Step step_ = Offline;
  Log& log_;
  MCP2515 can_;
  uint32_t since_ = 0, checked_ = 0, sent_ = 0;
  // TXREQ watchdog also catches an unacknowledged frame with no more traffic.
  uint32_t pendingAt_[3] = {};
  uint8_t pending_ = 0;
  Frame queue_[6];
  uint8_t head_ = 0, size_ = 0;
  bool testing_ = false, rx_ = false;
  void reset();
  bool configure();
  void recover(const char* reason);
};
}
