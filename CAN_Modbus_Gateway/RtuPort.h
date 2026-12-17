#pragma once
#include <stdint.h>

namespace gw {
namespace rtu {
// Serial1 receives in both configurations. The TX pin depends on board wiring.
void begin();
bool canSend(uint8_t size);
bool send(const uint8_t* data, uint8_t size);
bool sent();     // True after the final stop bit has completed.
void release();  // Also stops a timed-out transmission.
}
}
