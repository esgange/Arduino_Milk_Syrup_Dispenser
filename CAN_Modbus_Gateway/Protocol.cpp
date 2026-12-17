#include "Protocol.h"

namespace gw {
Status validate(const Request& r) {
  if (!r.unit || r.unit > 247) return Invalid;
  if (r.fc != Appliance) {
    if (r.fc < Coils || r.fc > WriteReg) return Unsupported;
    if (r.fc <= InputRegs) {
      if (!r.value || r.value > (r.fc <= Inputs ? 32 : 2) ||
          uint32_t(r.address) + r.value > 65536UL) return Invalid;
      return Ok;
    }
    if (r.fc == WriteCoil && r.value != 0 && r.value != 0xff00) return Invalid;
    return ENABLE_MODBUS_WRITES ? Ok : Disabled;
  }
  if (r.unit != Mega && r.unit != Wand) return Invalid;
  const uint16_t *w = r.w;
  if (w[0] == State) return r.page <= (r.unit == Mega ? 4 : 1) ? Ok : Invalid;
  if (w[0] < Clear || (w[0] > BeepOrOff && w[0] < DoseOrInit) ||
      w[0] > (r.unit == Mega ? DoseTenths : TriggerOrClean)) return Unsupported;
  if (r.start()) {
    if (r.unit == Mega) {
      if (r.can && !w[1]) return Invalid;
      if (w[0] == RinseOrFroth) {
        if (!duration(w[2])) return Invalid;
      } else {
        if (!motorId(w[2])) return Invalid;
        if (w[0] == TriggerOrClean) {
          if (!duration(w[3]) || w[4] > 1) return Invalid;
        } else if (!w[3] || w[3] > 9990 || w[4] > 1000 || w[5] > 1000 ||
                   (w[0] == DoseTenths ? (w[6] < 10 || w[6] > 6000) :
                                          (!w[6] || w[6] > 600))) return Invalid;
      }
    } else if ((w[0] == DoseOrInit && !duration(w[2])) ||
               (w[0] == RinseOrFroth && (!w[2] || !duration(w[3]))) ||
               (w[0] == TriggerOrClean && (!(w[2] || w[3] || w[4]) ||
                 w[2] > 6000 || w[3] > 6000 || w[4] > 6000))) return Invalid;
  }
  return ENABLE_APPLIANCE_CONTROL ? Ok : Disabled;
}

static bool number(const char* p, uint16_t& n, bool decimal = true) {
  if (*p < '0' || *p > '9') return false;
  uint32_t value = 0;
  while (*p >= '0' && *p <= '9') {
    value = value * 10 + (*p++ - '0');
    if (value > 65535) return false;
  }
  if (decimal) {
    value *= 10;
    if (*p == '.') {
      ++p;
      if (*p < '0' || *p > '9') return false;
      value += *p++ - '0';
    }
  }
  if (*p || value > 65535) return false;
  n = value;
  return true;
}
static bool motor(const char* token, bool legacy, uint16_t& id) {
  uint16_t n;
  if (*token == 's' || *token == 'm') {
    bool milk = *token == 'm';
    token += milk ? (!strncmp(token, "milk", 4) ? 4 : 1) :
                    (!strncmp(token, "sauce", 5) ? 5 : 1);
    if (!number(token, n, false) || !n || n > (milk ? MilkCount : SauceCount)) return false;
    id = (milk ? MilkBase : SauceBase) + n;
    return true;
  }
  if (!number(token, n, false)) return false;
  if (legacy) { id = n; return motorId(n); }
  // The Mega's unprefixed numeric selectors are physical header numbers.
  if (n >= 2 && n <= 12) id = 19 + n;
  else if (n >= 25 && n <= 45 && (n & 1)) id = (n < 33 ? 32 : 7) + (n - 25)/2;
  else return false;
  return true;
}
bool parseLine(char* text, Request& r) {
  char* a[6];
  uint8_t count = 0;
  for (char* p = text; *p;) {
    if (*p == ' ' || *p == '\t') { ++p; continue; }
    if (count == 6) return false;
    a[count++] = p;
    while (*p && *p != ' ' && *p != '\t') ++p;
    if (*p) *p++ = 0;
  }
  if (!count) return false;
  const bool legacy = !strncmp(a[0], "d.", 2);
  if (!strncmp(a[0], "c.", 2)) r.unit = Wand;
  const char* cmd = a[0] + ((legacy || r.unit == Wand) ? 2 : 0);
  uint16_t* w = r.w;
  if (!strcmp(cmd, "status")) { w[0] = State; r.extended = r.unit == Mega; }
  else if (!strcmp(cmd, "clear")) w[0] = Clear;
  else if (!strcmp(cmd, "abort")) w[0] = Abort;
  else if (r.unit == Wand) {
    if (!strcmp(cmd, "off")) w[0] = BeepOrOff;
    else {
      if (!strcmp(cmd, "init")) w[0] = DoseOrInit;
      else if (!strcmp(cmd, "froth")) w[0] = RinseOrFroth;
      else if (!strcmp(cmd, "clean")) w[0] = TriggerOrClean;
      else return false;
      if (count != r.words() - 1) return false;
      for (uint8_t i = 1; i < count; ++i) if (!number(a[i], w[i+1])) return false;
      return true;
    }
  } else if (!strcmp(cmd, "beep")) w[0] = BeepOrOff;
  else if (!strcmp(cmd, "rinse")) {
    w[0] = RinseOrFroth;
    return count == 2 && number(a[1], w[2]);
  } else if (!strcmp(cmd, "trigger")) {
    w[0] = TriggerOrClean;
    w[4] = count == 4;
    return (count == 3 || (count == 4 && (!strcmp(a[3], "speed") || !strcmp(a[3], "s")))) &&
           motor(a[1], legacy, w[2]) && number(a[2], w[3]);
  } else if (!strcmp(cmd, "dispense")) {
    if (count != 6 || !motor(a[1], legacy, w[2])) return false;
    for (uint8_t i = 2; i <= 5; ++i) if (!number(a[i], w[i+1])) return false;
    w[0] = DoseTenths;
    if (w[6] % 10 == 0) { w[0] = DoseOrInit; w[6] /= 10; }
    return true;
  } else return false;
  return count == 1;
}
}
