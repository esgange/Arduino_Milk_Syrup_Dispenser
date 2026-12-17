#pragma once
#include "Arduino.h"
#include <cassert>
enum { MSBFIRST, SPI_MODE0 };
enum CAN_SPEED { CAN_500KBPS, CAN_250KBPS, CAN_125KBPS };
enum CAN_CLOCK { MCP_8MHZ, MCP_16MHZ };
struct SPISettings { SPISettings(uint32_t,int,int) {} };
struct SPIClass {
  uint8_t buf[3] = {}, count = 0, regs[256] = {};
  void begin() {}
  void beginTransaction(SPISettings) { count = 0; }
  uint8_t transfer(uint8_t b) {
    buf[count++] = b;
    if (count == 1 && b == 0xc0) regs[0x0e] = 0x80;
    if (count != 3) return 0;
    if (buf[0] == 2) regs[buf[1] == 0x0f ? 0x0e : buf[1]] = b;
    return regs[buf[1]];
  }
  void endTransaction() {}
};
extern SPIClass SPI;
struct can_frame { uint32_t can_id; uint8_t can_dlc, data[8]; };
extern std::deque<can_frame> incoming, outgoing;
extern uint8_t flags;
struct MCP2515 {
  enum ERROR { ERROR_OK, ERROR_NOMSG, ERROR_ALLTXBUSY };
  enum MASK { MASK0, MASK1 };
  enum RXF { RXF0, RXF1, RXF2, RXF3, RXF4, RXF5 };
  enum { EFLG_TXBO = 32, EFLG_RX0OVR = 64, EFLG_RX1OVR = 128,
         CANINTF_ERRIF = 32, CANINTF_MERRF = 128 };
  MCP2515(uint8_t cs, uint32_t, SPIClass*) { assert(cs == 8); }
  ERROR setBitrate(CAN_SPEED, CAN_CLOCK) { return ERROR_OK; }
  ERROR setFilterMask(MASK,bool ext,uint16_t mask) { assert(!ext && mask == 2047); return ERROR_OK; }
  ERROR setFilter(RXF,bool ext,uint16_t id) { assert(!ext && id == 0x200); return ERROR_OK; }
  void clearInterrupts() {}
  void clearERRIF() {}
  void clearMERR() {}
  void clearRXnOVRFlags() { flags &= 63; }
  uint8_t getInterruptMask() { return SPI.regs[0x2b]; }
  uint8_t getInterrupts() { return incoming.empty() ? 0 : 1; }
  uint8_t getStatus() { return 0; }
  uint8_t getErrorFlags() { return flags; }
  ERROR sendMessage(can_frame* f) {
    if (SPI.regs[0x0e] == 0x40) { incoming.push_back(*f); irq(); }
    else outgoing.push_back(*f);
    return ERROR_OK;
  }
  ERROR readMessage(can_frame* f) {
    if (incoming.empty()) return ERROR_NOMSG;
    *f = incoming.front(); incoming.pop_front();
    return ERROR_OK;
  }
};
