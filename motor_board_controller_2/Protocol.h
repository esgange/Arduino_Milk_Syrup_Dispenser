#pragma once
#include <stddef.h>
#include "Controller.h"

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
