#pragma once
#include "config.h"
#include <string.h>

namespace gw {
enum Status : uint8_t {
  Ok, Timeout, BadCrc, Unsupported, Invalid, Exception, Busy, Unexpected, Disabled, Internal
};
enum Function : uint8_t {
  Coils = 1, Inputs, Holding, InputRegs, WriteCoil, WriteReg, Appliance = 0x17
};
// These CAN queries are answered locally. They are never RTU opcodes.
enum Query : uint8_t { Capabilities = 5, LineMap, Counters };
constexpr uint8_t SauceCount = 15, MilkCount = 7, RinserChannel = SauceCount + MilkCount + 1;
constexpr uint8_t SauceBase = 20, MilkBase = 10;
enum Operation : uint8_t {
  State = 1, Clear, Abort, BeepOrOff, DoseOrInit = 10, RinseOrFroth, TriggerOrClean,
  DoseTenths
};
constexpr uint8_t lastPage(uint8_t unit) { return unit == Mega ? 4 : 2; }
constexpr uint16_t TempInvalid = 2, TempValid = 3;  // 0 means legacy / unknown
inline uint16_t get16(const uint8_t *p) { return (uint16_t(p[0]) << 8) | p[1]; }
inline void put16(uint8_t *p, uint16_t n) { p[0] = n >> 8; p[1] = n; }
inline bool motorId(uint16_t n) {
  return (n > MilkBase && n <= MilkBase + MilkCount) ||
         (n > SauceBase && n <= SauceBase + SauceCount);
}
inline bool duration(uint16_t t) { return t && t <= 6000; }
struct Frame {
  uint8_t data[8] = {};
};
struct Request {
  uint8_t tid = 0, unit = Mega, fc = Appliance, page = 0;
  uint16_t address = 0, value = 0;
  // FC17 write block: opcode, echoed sequence, up to five operands
  uint16_t w[7] = {};
  bool can = false, extended = false;
  bool readOnly() const { return fc == Appliance ? w[0] == State : fc <= InputRegs; }
  bool start() const { return fc == Appliance && w[0] >= DoseOrInit; }
  uint8_t words() const {
    if (!start()) return 2;
    if (unit == Wand) return w[0] - DoseOrInit + 3;
    return w[0] == RinseOrFroth ? 3 : w[0] == TriggerOrClean ? 5 : 7;
  }
  uint8_t readWords() const {
    if (unit == Wand) return extended ? 7 : 6;
    return extended ? 15 : 13;
  }
};
struct Result {
  Status status = Ok;
  uint8_t exception = 0, data[4] = {};
  uint16_t regs[15] = {};
};
inline Frame response(const Request& r, Status s) {
  Frame f;
  f.data[0] = r.tid; f.data[1] = s; f.data[2] = r.unit; f.data[3] = r.fc;
  return f;
}
Status validate(const Request& r);
bool parseLine(char* text, Request& r);
}
