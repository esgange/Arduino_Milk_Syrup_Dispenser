#pragma once
#include "Protocol.h"

namespace mbc2 {
// 512 rotating slots in Mega EEPROM. One commit before a start, then change
// just its state byte when the output is off and completion is known.
template <class Storage>
class OperationJournal {
 public:
  explicit OperationJournal(Storage& memory) : memory_(memory) {}
  bool restore(uint16_t& next) {
    next = 1;
    found_ = false;
    bool clean = true, damaged = false;
    for (uint16_t slot = 0; slot < 512; ++slot) {
      uint8_t b[8];
      bool erased = true;
      for (uint8_t i = 0; i < 8; ++i) {
        b[i] = memory_.read(slot * 8 + i);
        if (b[i] != 0xFF) erased = false;
      }
      if (erased) continue;
      const uint16_t generation = scale_v2::get16(b + 2);
      if (b[1] != 0xD3 || generation % 512 != slot || !scale_v2::get16(b + 4) ||
          crc16(b + 1, 5) != scale_v2::get16(b + 6)) {
        damaged = true;
        continue;
      }
      if (!found_ || uint16_t(generation - generation_) < 0x8000) {
        generation_ = generation;
        next = scale_v2::get16(b + 4);
        clean = b[0] == kClean;
        found_ = true;
      }
    }
    storedNext_ = next;
    repair_ = damaged;
    return clean && !damaged;
  }
  bool save(uint16_t next, bool pending) {
    if (!pending && found_ && !repair_ && next == storedNext_) {
      const int address = (generation_ % 512) * 8;
      memory_.update(address, kClean);
      return memory_.read(address) == kClean;
    }
    const uint16_t generation = found_ ? uint16_t(generation_ + 1) : 0;
    const int address = (generation % 512) * 8;
    uint8_t b[8] = {uint8_t(pending ? 0xA5 : kClean), 0xD3};
    scale_v2::put16(b + 2, generation);
    scale_v2::put16(b + 4, next);
    scale_v2::put16(b + 6, crc16(b + 1, 5));
    memory_.update(address, 0);
    if (memory_.read(address) != 0) return false;
    for (uint8_t i = 1; i < 8; ++i) memory_.update(address + i, b[i]);
    memory_.update(address, b[0]);
    for (uint8_t i = 0; i < 8; ++i)
      if (memory_.read(address + i) != b[i]) return false;
    generation_ = generation;
    storedNext_ = next;
    found_ = true;
    repair_ = false;
    return true;
  }
 private:
  static constexpr uint8_t kClean = 0x5A;
  Storage& memory_;
  uint16_t generation_ = 0, storedNext_ = 0;
  bool found_ = false, repair_ = false;
};
}  // namespace mbc2
