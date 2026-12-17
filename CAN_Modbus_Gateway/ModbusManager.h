#pragma once
#include "Protocol.h"
#include "Log.h"

namespace gw {
class ModbusManager {
 public:
  explicit ModbusManager(Log& log) : log_(log) {}
  void begin();
  void submit(const Request& req);
  bool service(Result& result); // true exactly once per completed request
  static uint16_t crc(const uint8_t* bytes, uint8_t len);
  uint32_t timeouts = 0, crcErrors = 0;
 private:
  enum Step : uint8_t { Idle, WaitGap, Enable, WaitTx, Receive };
  Step step_ = Idle;
  Log& log_;
  Request req_;
  uint8_t tx_[MaxRequestBytes], rx_[35], txSize_ = 0, used_ = 0, retries_ = 0;
  bool invalid_ = false, guard_ = false;
  uint32_t lastUs_ = 0, sinceMs_ = 0, guardAt_ = 0;
  void build();
  Status parse(Result& result) const;
  bool finish(Status status, Result& result);
};
}
