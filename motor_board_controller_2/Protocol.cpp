#include "Protocol.h"
#include <string.h>

namespace mbc2 {
uint16_t crc16(const uint8_t* data, size_t size) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; ++j) crc = (crc >> 1) ^ ((crc & 1) ? 0xA001 : 0);
  }
  return crc;
}
static uint16_t word(const uint8_t* data) {
  return (uint16_t(data[0]) << 8) | data[1];
}
static size_t appendCrc(uint8_t* response, size_t n) {
  const uint16_t crc = crc16(response, n);
  response[n++] = crc & 0xFF;
  response[n++] = crc >> 8;
  return n;
}
static size_t exception(uint8_t* response, uint8_t function, uint8_t code) {
  response[0] = kSlaveId;
  response[1] = function | 0x80;
  response[2] = code;
  return appendCrc(response, 3);
}
size_t processModbus(const uint8_t* data, size_t size, uint8_t* response,
                     size_t capacity, Controller& controller) {
  if (size < 4 || size > 256 || capacity < 5 || data[0] != kSlaveId) return 0;
  const uint16_t received = data[size - 2] | (uint16_t(data[size - 1]) << 8);
  if (crc16(data, size - 2) != received) return 0;
  if (data[1] != 0x17) return exception(response, data[1], 1);
  if (size < 13) return exception(response, data[1], 3);
  const uint16_t readStart = word(data + 2), readQty = word(data + 4);
  const uint16_t writeStart = word(data + 6), writeQty = word(data + 8);
  // Only an explicit full STATUS may probe scales. Keep every legacy range
  // check in place for writes, especially starts with an invalid read window.
  const bool details = readStart == 0x100 && readQty == 15 && size >= 17 &&
                       writeQty == 2 && word(data + 11) == Status;
  if (!readQty || (!details && readQty > 13) || writeQty < 2 || writeQty > 7 ||
      data[10] != 2 * writeQty || size != size_t(13 + 2 * writeQty))
    return exception(response, data[1], 3);
  if (readStart < 0x100 || (!details && uint32_t(readStart) + readQty > 0x10D) || writeStart != 0)
    return exception(response, data[1], 2);
  if (capacity < size_t(5 + 2 * readQty)) return 0;

  Command c;
  c.opcode = word(data + 11);
  c.seq = word(data + 13);
  uint16_t expected = 2;
  switch (c.opcode) {
    case Dispense: case DispenseTenths: expected = 7; break;
    case Rinse: expected = 3; break;
    case Trigger: expected = 5; break;
    default: break;
  }
  if (writeQty != expected) return exception(response, data[1], 3);
  if (c.opcode == Dispense || c.opcode == DispenseTenths) {
    c.motorId = word(data + 15);
    c.targetX10 = word(data + 17);
    c.slowPctX10 = word(data + 19);
    c.softPctX10 = word(data + 21);
    // Opcode 10 still sends whole seconds. Check before scaling on 16-bit AVR.
    // An out-of-range timeout stays zero and fails command validation.
    const uint16_t seconds = word(data + 23);
    if (c.opcode == DispenseTenths) {
      c.opcode = Dispense;
      c.timeoutX10 = seconds;  // Already in tenths. Same validation as USB.
    } else if (seconds <= kMaxRunMs / 1000) c.timeoutX10 = seconds * 10U;
  } else if (c.opcode == Trigger) {
    c.motorId = word(data + 15);
    c.durationX10 = word(data + 17);
    c.flags = word(data + 19);
  } else if (c.opcode == Rinse) {
    c.durationX10 = word(data + 15);
  }
  const Error error = c.opcode == Beep ? controller.testBeep() : controller.execute(c, true);
  uint16_t regs[15];
  if (details) {
    ScaleState scales[2];
    controller.scaleStatus(scales);
    regs[13] = (uint16_t(scales[0]) << 8) | uint16_t(scales[1]);
    regs[14] = (uint16_t(controller.scaleIssue()) << 8) |
               (controller.speedHigh() ? 1 : 0) | (controller.extraLow() ? 2 : 0) |
               (controller.hasWeight() ? 4 : 0);
  }
  controller.result(error, c.seq, regs);
  regs[11] = controller.nextId();
  regs[12] = controller.lastModbusId();
  response[0] = kSlaveId;
  response[1] = 0x17;
  response[2] = readQty * 2;
  size_t n = 3;
  for (uint16_t i = 0; i < readQty; ++i) {
    const uint16_t value = regs[readStart - 0x100 + i];
    response[n++] = value >> 8;
    response[n++] = value & 0xFF;
  }
  return appendCrc(response, n);
}

void RtuReceiver::feed(uint8_t byte, uint32_t nowUs) {
  lastUs_ = nowUs;
  pending_ = true;
  if (size_ == sizeof(data_)) overflow_ = true;
  if (!overflow_) data_[size_++] = byte;
}

bool LineReceiver::feed(char byte) {
  if (byte == '\r' || byte == '\n') return size_ != 0 || invalid_;
  if ((byte < 32 && byte != '\t') || byte > 126 || size_ == sizeof(data_) - 1) {
    invalid_ = true;
  } else if (!invalid_) {
    data_[size_++] = byte;
    data_[size_] = 0;
  }
  return false;
}

static bool equal(const char* a, const char* b) {
  while (*a && *b) {
    const char lower = *a >= 'A' && *a <= 'Z' ? *a + ('a' - 'A') : *a;
    if (lower != *b) return false;
    ++a; ++b;
  }
  return !*a && !*b;
}
static bool number(const char* text, bool decimal, uint16_t& result) {
  // Deliberately no atof/toInt: no signs, NaN, exponent, suffix or truncation.
  if (*text < '0' || *text > '9') return false;
  uint32_t whole = 0;
  while (*text >= '0' && *text <= '9') {
    whole = whole * 10 + (*text++ - '0');
    if (whole > 65535) return false;
  }
  uint8_t fraction = 0;
  if (decimal && *text == '.') {
    ++text;
    if (*text < '0' || *text > '9') return false;
    fraction = *text++ - '0';
  }
  if (*text) return false;
  const uint32_t value = decimal ? whole * 10 + fraction : whole;
  if (value > 65535) return false;
  result = static_cast<uint16_t>(value);
  return true;
}
static uint16_t motor(const char* text) {
  char lower[16];
  const size_t len = strlen(text);
  if (len >= sizeof(lower)) return 0;
  for (size_t i = 0; i <= len; ++i)
    lower[i] = text[i] >= 'A' && text[i] <= 'Z' ? text[i] + ('a' - 'A') : text[i];
  const char* digits = lower;
  uint8_t group = 0;
  if (strncmp(lower, "milk", 4) == 0) { digits += 4; group = 1; }
  else if (*lower == 'm') { ++digits; group = 1; }
  else if (strncmp(lower, "sauce", 5) == 0) { digits += 5; group = 2; }
  else if (*lower == 's') { ++digits; group = 2; }
  uint16_t n;
  if (!number(digits, false, n)) return 0;
  if (group == 1) return n >= 1 && n <= kMilkCount ? kMilkIdBase + n : 0;
  if (group == 2) return n >= 1 && n <= kSauceCount ? kSauceIdBase + n : 0;
  for (uint8_t i = 0; i < 22; ++i) if (kMotorPins[i] == n) return idFromChannel(i + 1);
  return 0;
}
bool parseCli(const char* line, Command& c) {
  char buffer[120];
  const size_t size = strlen(line);
  if (size >= sizeof(buffer)) return false;
  memcpy(buffer, line, size + 1);
  char* tokens[7];
  uint8_t count = 0;
  char* p = buffer;
  while (*p) {
    while (*p == ' ' || *p == '\t') ++p;
    if (!*p) break;
    if (count == 7) return false;
    tokens[count++] = p;
    while (*p && *p != ' ' && *p != '\t') ++p;
    if (*p) *p++ = 0;
  }
  if (!count) return false;
  c = Command();
  if (equal(tokens[0], "status")) c.opcode = Status;
  else if (equal(tokens[0], "clear")) c.opcode = Clear;
  else if (equal(tokens[0], "abort")) c.opcode = Abort;
  else if (equal(tokens[0], "rinse")) {
    c.opcode = Rinse;
    return count == 2 && number(tokens[1], true, c.durationX10);
  } else if (equal(tokens[0], "trigger")) {
    c.opcode = Trigger;
    if (count != 3 && count != 4) return false;
    c.motorId = motor(tokens[1]);
    if (!c.motorId || !number(tokens[2], true, c.durationX10)) return false;
    if (count == 4) {
      if (!equal(tokens[3], "s") && !equal(tokens[3], "speed")) return false;
      c.flags = 1;
    }
    return true;
  } else if (equal(tokens[0], "dispense")) {
    c.opcode = Dispense;
    if (count != 6) return false;
    c.motorId = motor(tokens[1]);
    return c.motorId && number(tokens[2], true, c.targetX10) &&
        number(tokens[3], true, c.slowPctX10) && number(tokens[4], true, c.softPctX10) &&
        number(tokens[5], true, c.timeoutX10);
  } else return false;
  return count == 1;
}
}  // namespace mbc2
