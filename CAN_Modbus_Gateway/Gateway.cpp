#include "Gateway.h"

namespace gw {
namespace {
const char* statusText(uint8_t status) {
  const char* const names[] = {"OK", "Modbus timeout", "CRC error", "unsupported",
      "invalid request", "Modbus exception", "busy", "unexpected reply or start ID",
      "writes disabled", "communication error"};
  return status < 10 ? names[status] : "?";
}
const char* fault(uint16_t error) {
  const char* const names[] = {"None", "Busy", "MotorFault", "LeakFault", "ScaleFault",
      "Timeout", "BadArgs", "InvalidCommand", "Aborted", "HardwareLocked", "NotReady",
      "SequenceError", "LinkFault", "Interrupted", "OverLoad"};
  return error < 15 ? names[error] : "?";
}
const char* scale(uint8_t state) {
  const char* const names[] = {"unchecked", "online", "no reply", "invalid reply",
      "bus timeout", "sensor fault", "in use", "waiting", "taring", "ready"};
  return state < 10 ? names[state] : "?";
}
const char* phase(uint16_t n) {
  const char* const names[] = {"IDLE", "TARING", "motor off delay", "relay settling",
                               "RUNNING", "FINISHING", "FAULT"};
  return n < 7 ? names[n] : "?";
}
const char* issue(uint8_t n) {
  const char* const names[] = {"none", "tare request", "tare timeout", "read failed",
      "dose mismatch", "measurement", "stale", "cutoff before start", "no reply",
      "invalid reply", "bus timeout", "sensor fault"};
  return n < 12 ? names[n] : "?";
}
void encode(const Request& req, const Result& res, Frame& reply) {
  uint8_t* p = reply.data + 4;
  if (res.status == Exception) { p[0] = res.exception; return; }
  if (res.status != Ok) return;
  if (req.fc != Appliance) { memcpy(p, res.data, 4); return; }
  const uint16_t* v = res.regs;
  switch (req.page) {
    case 0: p[0] = v[1]; p[1] = v[2]; p[2] = v[7]; p[3] = v[8]; break;
    case 1: put16(p, v[4]); put16(p + 2, v[5]); break;
    case 2:
      if (req.unit == Wand) {
        // Only expose a numeric temperature alongside an explicit valid flag.
        put16(p, v[6] == TempValid ? v[4] : 0);
        put16(p + 2, v[6]);
      } else {
        put16(p, v[11]);
        put16(p + 2, v[12]);
      }
      break;
    case 3: put16(p, v[9]); p[2] = v[10]; p[3] = v[6]; break;
    case 4: put16(p, v[13]); put16(p + 2, v[14]); break;
  }
}
}
void Gateway::begin() {
  Serial.begin(UsbBaud);
  bus_.begin();
  can_.begin();
  log_.line("Nano Every | RTU %lu 8N1 | appliance control %s | FC05/06 %s",
      (unsigned long)MODBUS_BAUD, ENABLE_APPLIANCE_CONTROL ? "on" : "off",
      ENABLE_MODBUS_WRITES ? "on" : "off");
  log_.line("RS485 TX=D%u RX=D%u DE=D%u", RS485_TX_ON_D0 ? 0U : 1U, RS485_TX_ON_D0 ? 1U : 0U, Direction);
  help();
}
void Gateway::help() {
  log_.line("Mega | help list status clear abort beep");
  log_.line("trigger <motor> <seconds> [speed] | rinse <seconds>");
  log_.line("dispense <motor> <grams> <slowPct> <softPct> <timeout_s>");
  log_.line("Use Sauce1..15 or Milk1..7. Poll status for completion.");
  log_.line("Steam | c.status c.clear c.abort c.off c.init <s> c.froth <C> <s>");
  log_.line("c.clean <valve_s> <steam_s> <standby_s> | stats");
}
void Gateway::console() {
  if (length_ && uint32_t(millis() - lineAt_) >= LineMs) invalid_ = true;
  if (Serial.available() >= SERIAL_RX_BUFFER_SIZE - 1) invalid_ = true;
  for (uint8_t i = 0; i < 16 && Serial.available(); ++i) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      line_[length_] = 0;
      if (invalid_) log_.line("Discarded invalid or incomplete line");
      else if (length_) command(line_);
      length_ = 0;
      invalid_ = false;
      return;
    }
    if (invalid_) continue;
    if (length_ >= sizeof(line_) - 1 || (c < 32 && c != '\t') || c > 126) {
      invalid_ = true;
      continue;
    }
    if (!length_) lineAt_ = millis();
    line_[length_++] = c >= 'A' && c <= 'Z' ? c + 32 : c;
  }
}
void Gateway::command(char* text) {
  while (*text == ' ' || *text == '\t') ++text;
  size_t n = strlen(text);
  while (n && (text[n-1] == ' ' || text[n-1] == '\t')) text[--n] = 0;
  if (!*text) return;
  if (!strcmp(text, "help") || !strcmp(text, "d.help") || !strcmp(text, "c.help")) return help();
  if (!strcmp(text, "list") || !strcmp(text, "d.list")) {
    log_.line("1-15 Sauce1..15 (s1..s15) IDs 21..35 | 16-22 Milk1..7 (m1..m7) IDs 11..17");
    log_.line("23 Rinser (rinse) | numbers use Mega pins, d. numbers use Modbus IDs");
    return;
  }
  if (!strcmp(text, "stats")) {
    log_.line("MCP2515 %s | %u kbps | %u MHz | RTU %lu 8N1",
        can_.online() ? "ready" : "offline", CAN_KBPS, CAN_OSC_MHZ, (unsigned long)MODBUS_BAUD);
    log_.line("ok=%lu failed=%lu timeouts=%lu CRC=%lu CAN overflow=%lu bus off=%lu lost=%lu log drops=%lu",
        (unsigned long)succeeded_, (unsigned long)failed_, (unsigned long)bus_.timeouts,
        (unsigned long)bus_.crcErrors, (unsigned long)can_.overflows, (unsigned long)can_.busOff,
        (unsigned long)can_.lost, (unsigned long)log_.dropped);
    return;
  }
  Request r;
  if (!parseLine(text, r)) return reject(r, Invalid);
  if (busy_ && !stop_ && (r.w[0] == Abort || (r.unit == Wand && r.w[0] == BeepOrOff))) {
    if (validate(r) != Ok) return reject(r, validate(r));
    stop_ = true;
    queuedStop_ = r;
    return;
  }
  submit(r);
}
void Gateway::reject(const Request& r, Status s) {
  ++failed_;
  if (r.can) can_.send(response(r, s));
  else log_.line("Rejected | %s", statusText(s));
}

// FC17 uses the four payload bytes after the opcode. Long commands are
// staged by transaction, unit and operation. Only the final frame can act.
void Gateway::request(const Frame& f, uint8_t length) {
  const uint8_t* p = f.data;
  Request r;
  r.can = true;
  r.tid = p[0]; r.unit = p[1]; r.fc = p[2];
  if (length != 8) { expected_ = 0; return reject(r, Invalid); }
  if (busy_ || stop_) return reject(r, Busy);
  if (r.fc != Appliance) {
    if (expected_) return reject(r, Busy);
    if (p[7]) return reject(r, Invalid);
    r.address = get16(p + 3); r.value = get16(p + 5);
    return submit(r);
  }
  if (r.unit != Mega && r.unit != Wand) return reject(r, Invalid);
  const uint8_t op = p[3];
  uint16_t a = get16(p + 4), b = get16(p + 6);
  if (op == Abort || (r.unit == Wand && op == BeepOrOff)) expected_ = 0;
  if (expected_) {
    if (r.tid != staged_.tid || r.unit != staged_.unit) return reject(r, Busy);
    const uint8_t wanted = expected_;
    expected_ = 0;
    if (op != wanted) return reject(r, Invalid);
    if (op == 0x4a) {
      staged_.w[3] = a; staged_.w[4] = b;
      expected_ = DoseOrInit;
      return;
    }
    if (op == DoseOrInit) {
      staged_.w[5] = a; staged_.w[6] = b;
      if (b % 10) staged_.w[0] = DoseTenths;
      else staged_.w[6] /= 10;
    } else {
      if (b) return reject(r, Invalid);
      if (r.unit == Mega) staged_.w[3] = a;
      else staged_.w[4] = a;
    }
    return submit(staged_);
  }
  if (op >= Capabilities && op <= Counters) {
    if (b) return reject(r, Invalid);
    return query(r, op, a);
  }
  if (op == 0x8c || (op == 0x8a && r.unit == Mega)) {
    if (!ENABLE_APPLIANCE_CONTROL) return reject(r, Disabled);
    r.w[0] = op & 0x7f;
    if (r.unit == Mega) {
      if (!a || !motorId(p[6]) || p[7] > (op == 0x8c ? 1 : 0)) return reject(r, Invalid);
      r.w[1] = a; r.w[2] = p[6]; r.w[4] = p[7];
    } else {
      r.w[2] = a; r.w[3] = b;
    }
    staged_ = r;
    expected_ = op == 0x8a ? 0x4a : TriggerOrClean;
    stagedAt_ = millis();
    return;
  }
  r.w[0] = op;
  if (op == State) {
    if (p[5] || b) return reject(r, Invalid);
    r.page = p[4]; r.extended = r.page == lastPage(r.unit);
  } else if (op >= Clear && op <= BeepOrOff) {
    if (a || b) return reject(r, Invalid);
  } else if (op == RinseOrFroth) {
    if (r.unit == Mega) { r.w[1] = a; r.w[2] = b; }
    else { r.w[2] = a; r.w[3] = b; }
  } else if (r.unit == Wand && op == DoseOrInit && !b) r.w[2] = a;
  else return reject(r, Invalid);
  submit(r);
}

// Read-only counterparts of console help, list and stats. The capability
// mask describes this build, even when the corresponding slave is unplugged.
void Gateway::query(const Request& r, uint8_t op, uint16_t index) {
  Frame reply = response(r, Ok);
  uint8_t* out = reply.data + 4;
  if (op == Capabilities) {
    if (index) return reject(r, Invalid);
    out[0] = 1;  // CAN interface revision
    out[1] = lastPage(r.unit);  // last status page
    uint16_t mask = (1U << State) | (1U << Capabilities);
    if (r.unit == Mega) mask |= (1U << LineMap) | (1U << Counters);
    if (ENABLE_APPLIANCE_CONTROL)
      mask |= (1U << Clear) | (1U << Abort) | (1U << BeepOrOff) |
              (1U << DoseOrInit) | (1U << RinseOrFroth) | (1U << TriggerOrClean);
    put16(out + 2, mask);
  } else if (r.unit != Mega) {
    return reject(r, Invalid);
  } else if (op == LineMap) {
    if (index > RinserChannel) return reject(r, Invalid);
    out[0] = index;
    if (!index) {
      out[1] = SauceCount;
      out[2] = MilkCount;
      out[3] = RinserChannel;
    } else if (index == RinserChannel) {
      out[1] = 3;  // dedicated rinse operation, no ingredient ID
    } else {
      const bool milk = index > SauceCount;
      out[1] = milk ? 1 : 2;  // match the Mega scale identifiers
      out[2] = milk ? index - SauceCount : index;
      out[3] = (milk ? MilkBase : SauceBase) + out[2];
    }
  } else {
    const uint32_t values[] = {succeeded_, failed_, bus_.timeouts, bus_.crcErrors,
                               can_.overflows, can_.busOff, can_.lost, log_.dropped};
    if (index >= sizeof(values) / sizeof(values[0])) return reject(r, Invalid);
    put16(out, values[index] >> 16);
    put16(out + 2, uint16_t(values[index]));
  }
  can_.send(reply);
}

void Gateway::submit(Request r) {
  if (busy_) return reject(r, Busy);
  const Status status = validate(r);
  if (status != Ok) return reject(r, status);
  if (r.start() && tracks_[r.unit == Wand].uncertain) {
    if (!r.can) log_.line("Outcome unknown | inspect delivery and clear first");
    return reject(r, Unexpected);
  }
  if (expected_) {
    if (r.w[0] != Abort && !(r.unit == Wand && r.w[0] == BeepOrOff)) return reject(r, Busy);
    expected_ = 0;
  }
  current_ = r;
  busy_ = true;
  began_ = millis();
  checking_ = r.unit == Mega && r.start();
  if (checking_) {
    Request check;
    check.w[0] = State;
    check.w[1] = ++cookie_;
    bus_.submit(check);
  } else {
    if (r.fc == Appliance) current_.w[1] = ++cookie_;
    bus_.submit(current_);
  }
}

void Gateway::complete(Result& res) {
  Request& r = current_;
  uint16_t* v = res.regs;
  Track& track = tracks_[r.unit == Wand];
  if (res.status == Exception && (res.exception == 2 || res.exception == 3) &&
      r.extended && !r.can && r.w[0] == State) {
    // Only USB status reads may fall back. Never resend a control.
    if (r.unit == Mega) log_.line("Legacy Mega | scale details unavailable");
    r.extended = false;
    r.w[1] = ++cookie_;
    bus_.submit(r);
    return;
  }
  if (checking_ && res.status == Ok) {
    if ((stop_ && queuedStop_.unit == Mega) || v[2] == 1) res.status = Busy;
    else if (r.can && !can_.online()) res.status = Internal;
    else if ((r.can && r.w[1] != v[11]) || (track.id && track.id != v[12])) {
      if (track.id && track.id != v[12]) track.uncertain = true;
      res.status = Unexpected;
    } else if (v[2] == 0 && !v[1] && v[10]) {
      track.id = 0;
      r.w[1] = v[11];
      checking_ = false;
      bus_.submit(r);
      return;
    } else if (!v[1]) res.status = Disabled;
  }
  if (r.fc == Appliance && !checking_) {
    if (res.status == Ok) {
      if (r.start() && !v[1]) {
        if (v[2] != 1 || (r.unit == Mega && (v[12] != r.w[1] ||
            v[11] != (r.w[1] == 65535 ? 1 : r.w[1] + 1)))) res.status = Unexpected;
        else track.id = r.w[1] ? r.w[1] : 1;
      } else if (r.w[0] == Clear && !v[1] && !v[2]) track = Track();
      else if (r.w[0] == State && track.id) {
        if (r.unit == Mega && v[12] != track.id) {
          track.uncertain = true;
          if (!r.can) log_.line("Start ID changed | outcome unknown | inspect and clear");
        }
        if (v[2] != 1 || track.uncertain) track.id = 0;
      } else if (r.w[0] == Abort || (r.unit == Wand && r.w[0] == BeepOrOff)) track.id = 0;
    }
    if (res.status != Ok && res.status != Exception && (r.start() || track.id)) {
      track.uncertain = true;
      track.id = 0;
      if (!r.can) log_.line("Outcome unknown | inspect before clear | no retry");
    }
    track.checked = millis();
  }
  if (res.status == Ok) ++succeeded_;
  else ++failed_;
  if (r.can) {
    Frame reply = response(r, res.status);
    encode(r, res, reply);
    can_.send(reply);
  } else print(res);
  if (DEBUG_FRAMES) log_.line("Gateway %s | %lu ms | CRC=%lu timeouts=%lu", statusText(res.status),
        (unsigned long)uint32_t(millis() - began_), (unsigned long)bus_.crcErrors,
        (unsigned long)bus_.timeouts);
  busy_ = checking_ = false;
}

void Gateway::print(const Result& res) {
  const uint16_t* v = res.regs;
  if (res.status == Exception) return log_.line("Modbus exception %u", res.exception);
  if (res.status != Ok) return log_.line("Gateway | %s", statusText(res.status));
  bool wand = current_.unit == Wand;
  char motor[12] = "-";
  if (v[8] == 23) strcpy(motor, "Rinser");
  else if (v[8]) snprintf(motor, sizeof(motor), v[8] <= 15 ? "Sauce%u" : "Milk%u",
                          v[8] <= 15 ? v[8] : v[8] - 15U);
  if (current_.start() && !v[1]) {
    if (wand) log_.line("Steam accepted | poll c.status");
    else log_.line("Mega accepted | motor=%s | ID=%u | poll status", motor, current_.w[1]);
    return;
  }
  if (wand) {
    const char* state = v[2] == 7 ? "OFF" : v[2] == 1 ? "ACTIVE" : v[2] ? "FAULT" : "IDLE";
    const char* error = fault(v[1] ? v[1] : v[2] == 6 ? 8 : v[2] == 5 ? 5 : 0);
    if (current_.w[0] != State) {
      log_.line("Steam | %s | error=%s", state, error);
      return;
    }
    char value[16] = "unknown";
    if (current_.extended && v[6] == TempValid)
      snprintf(value, sizeof(value), "%u.%u C", v[4]/10U, v[4]%10U);
    else if (current_.extended && v[6] == TempInvalid) strcpy(value, "invalid/open");
    log_.line("Steam | %s | error=%s | temperature=%s | elapsed=%u.%u s",
        state, error, value, v[5]/10U, v[5]%10U);
    return;
  }
  if (current_.w[0] == BeepOrOff && !v[1]) return log_.line("Mega | 1 short beep");
  char weight[16] = "-";
  if (v[1] == 14) strcpy(weight, ">999.0 g");
  else if (v[8] && v[8] != 23 && (!current_.extended || (v[14] & 4)))
    snprintf(weight, sizeof(weight), "%u.%u g", v[4]/10U, v[4]%10U);
  log_.line("Mega | %s | error=%s (%u) | motor=%s | weight=%s | elapsed=%u.%u s | next=%u last=%u",
      phase(v[7]), fault(v[1]), v[1], motor, weight, v[5]/10U, v[5]%10U, v[11], v[12]);
  if (current_.extended) {
    log_.line("Speed=%s%s | Sauce scale=%s | Milk scale=%s | issue=%s%s",
        v[14]&1 ? "HIGH" : "LOW", v[14]&2 ? " | timeout extension" : "",
        scale(v[13] & 255), scale(v[13] >> 8), issue(v[14] >> 8), v[10] ? "" : " | locked");
  }
}
void Gateway::poll() {
#if ACTIVE_POLL_MS > 0
  if (!PollMs || busy_ || expected_ || length_ || invalid_) return;
  for (uint8_t i = 0; i < 2; ++i) {
    if (!tracks_[i].id || uint32_t(millis() - tracks_[i].checked) < PollMs) continue;
    Request r;
    r.unit = i ? Wand : Mega; r.w[0] = State; r.extended = i == 1;
    submit(r);
    return;
  }
#endif
}
void Gateway::service() {
  Result result;
  if (bus_.service(result)) complete(result);
  if (stop_ && !busy_) { stop_ = false; submit(queuedStop_); }
  if (expected_ && uint32_t(millis() - stagedAt_) >= FragmentMs) {
    reject(staged_, Invalid);
    expected_ = 0;
  }
  can_.service();
  if (!can_.online()) expected_ = 0;
  // Drain both hardware buffers, but never starve the UART on a saturated bus.
  for (uint8_t n = 0; n < 4; ++n) {
    Frame frame;
    uint8_t length;
    if (!can_.receive(frame, length)) break;
    request(frame, length);
  }
  console();
  poll();
  log_.drain();
}
}
