#pragma once
#include "CanManager.h"
#include "ModbusManager.h"

namespace gw {
class Gateway {
 public:
  Gateway() : bus_(log_), can_(log_) {}
  void begin();
  void service();
 private:
  Log log_;
  ModbusManager bus_;
  CanManager can_;
  struct Track {
    uint16_t id = 0;
    bool uncertain = false;
    uint32_t checked = 0;
  } tracks_[2];
  Request current_, staged_, queuedStop_;
  uint8_t expected_ = 0;
  uint32_t stagedAt_ = 0, began_ = 0;
  bool busy_ = false, checking_ = false, stop_ = false;
  uint16_t cookie_ = 0x8000;
  uint32_t succeeded_ = 0, failed_ = 0;
  char line_[120];
  uint8_t length_ = 0;
  bool invalid_ = false;
  uint32_t lineAt_ = 0;
  void help();
  void console();
  void command(char* data);
  void request(const Frame& f, uint8_t length);
  void query(const Request& r, uint8_t op, uint16_t index);
  void submit(Request r);
  void reject(const Request& r, Status status);
  void complete(Result& result);
  void print(const Result& result);
  void poll();
};
}
