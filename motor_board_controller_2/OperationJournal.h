#pragma once
#include "Protocol.h"

namespace mbc2 {
// Rotate the next transaction ID through 512 slots. Older firmware used the
// first byte for pending/clean. Either committed value carries a usable ID.
// A torn write cannot enable a motor because saveNextId verifies every byte.
template <class Storage>
class OperationJournal {
 public:
  explicit OperationJournal(Storage& memory) : memory_(memory) {}
  uint16_t restoreNextId() {
    uint16_t next = 1;
    found_ = false;
    for (uint16_t slot = 0; slot < 512; ++slot) {
      uint8_t b[8];
      b[0] = memory_.read(slot * 8);
      if (b[0] != kCommitted && b[0] != 0xA5) continue;
      for (uint8_t i = 1; i < 8; ++i) b[i] = memory_.read(slot * 8 + i);
      const uint16_t generation = scale_v2::get16(b + 2);
      if (b[1] != 0xD3 || generation % 512 != slot || !scale_v2::get16(b + 4) ||
          crc16(b + 1, 5) != scale_v2::get16(b + 6)) continue;
      if (!found_ || uint16_t(generation - generation_) < 0x8000) {
        generation_ = generation;
        next = scale_v2::get16(b + 4);
        found_ = true;
      }
    }
    return next;
  }
  bool saveNextId(uint16_t next) {
    const uint16_t generation = found_ ? uint16_t(generation_ + 1) : 0;
    const int address = (generation % 512) * 8;
    uint8_t b[8] = {kCommitted, 0xD3};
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
    found_ = true;
    return true;
  }
 private:
  static constexpr uint8_t kCommitted = 0x5A;
  Storage& memory_;
  uint16_t generation_ = 0;
  bool found_ = false;
};
}  // namespace mbc2
