#pragma once
#include <math.h>
#include <stdint.h>

namespace wand {
struct TemperatureReading {
  uint16_t tenths;
  uint16_t flags;
};

// Register 0x0106 was zero in v2.4. Bit 1 announces validity support.
// Evaluate validity once so 0x0104 and 0x0106 always describe the same sample.
inline TemperatureReading reading(bool sensorOk, float celsius) {
  if (!sensorOk || !isfinite(celsius)) return {0, 2};
  long value = lroundf(celsius * 10.0f);
  if (value < 0) value = 0;
  if (value > 65535) value = 65535;
  return {uint16_t(value), 3};
}
}
