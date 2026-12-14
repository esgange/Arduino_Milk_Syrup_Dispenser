#pragma once
#include <stdint.h>

// Keep both sketch copies identical. All multibyte fields are little endian.
namespace scale_v2 {
constexpr uint8_t Version = 0xA2, Arm = 'A', Cancel = 'C';
constexpr uint8_t CommandSize = 7, ReplySize = 9;
constexpr uint8_t Ready = 1, Healthy = 2, Hit = 4, Over = 8, Under = 16, Failure = 32;
constexpr uint8_t Valid = Ready | Healthy;
constexpr uint16_t MaxWeight = 9990;
inline uint16_t get16(const uint8_t* p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}
inline void put16(uint8_t* p, uint16_t n) {
  p[0] = uint8_t(n);
  p[1] = uint8_t(n >> 8);
}
inline uint8_t crc(const uint8_t* bytes, uint8_t count) {
  uint8_t c = 0;
  while (count--) {
    c ^= *bytes++;
    for (uint8_t i = 0; i < 8; ++i)
      c = uint8_t((c << 1) ^ ((c & 0x80) ? 0x07 : 0));
  }
  return c;
}
}  // namespace scale_v2
