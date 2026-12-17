#pragma once
#include "config.h"
#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

namespace gw {
// Bounded USB output. Formatting never waits for a host or makes Serial block.
class Log {
  char bytes_[768];
  uint16_t head_ = 0, used_ = 0;
  uint16_t room() const { return sizeof(bytes_) - used_; }
  void put(char c) {
    bytes_[(head_ + used_) % sizeof(bytes_)] = c;
    ++used_;
  }
 public:
  uint32_t dropped = 0;
  void line(const char* fmt, ...) {
    char s[190];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(s, sizeof(s), fmt, args);
    va_end(args);
    if (n < 0 || size_t(n) >= sizeof(s) || room() < size_t(n) + 2) { ++dropped; return; }
    for (int i = 0; i < n; ++i) put(s[i]);
    put('\r'); put('\n');
  }
  void frame(const char* tag, const uint8_t* data, uint8_t len) {
    if (!DEBUG_FRAMES) return;
    if (room() < 240) { ++dropped; return; }
    const char* hex = "0123456789ABCDEF";
    while (*tag) put(*tag++);
    for (uint8_t i = 0; i < len; ++i) {
      put(' '); put(hex[data[i] >> 4]); put(hex[data[i] & 15]);
    }
    put('\r'); put('\n');
  }
  void drain() {
    int n = Serial.availableForWrite();
    if (n > 24) n = 24;
    while (used_ && n-- > 0) {
      Serial.write(uint8_t(bytes_[head_]));
      head_ = (head_ + 1) % sizeof(bytes_);
      --used_;
    }
  }
};
}
