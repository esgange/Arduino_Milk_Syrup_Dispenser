#include "ModbusManager.h"

namespace gw {
uint16_t ModbusManager::crc(const uint8_t* bytes, uint8_t len) {
  uint16_t value = 0xffff;
  while (len--) {
    value ^= *bytes++;
    for (uint8_t bit = 0; bit < 8; ++bit)
      value = (value >> 1) ^ ((value & 1) ? 0xa001 : 0);
  }
  return value;
}

void ModbusManager::begin() {
  digitalWrite(Direction, LOW);
  pinMode(Direction, OUTPUT);
  Serial1.begin(MODBUS_BAUD, SERIAL_8N1);
  lastUs_ = micros();
}
void ModbusManager::build() {
  tx_[0] = req_.unit; tx_[1] = req_.fc;
  if (req_.fc == Appliance) {
    put16(tx_ + 2, 0x100); put16(tx_ + 4, req_.readWords());
    put16(tx_ + 6, 0); put16(tx_ + 8, req_.words());
    tx_[10] = 2 * req_.words();
    for (uint8_t i = 0; i < req_.words(); ++i) put16(tx_ + 11 + 2*i, req_.w[i]);
    txSize_ = 11 + tx_[10];
  } else {
    put16(tx_ + 2, req_.address); put16(tx_ + 4, req_.value);
    txSize_ = 6;
  }
  const uint16_t sum = crc(tx_, txSize_);
  tx_[txSize_++] = sum;
  tx_[txSize_++] = sum >> 8;
}
void ModbusManager::submit(const Request& req) {
  req_ = req;
  retries_ = req.readOnly() ? READ_RETRIES : 0;
  build();
  step_ = WaitGap;
  sinceMs_ = millis();
  used_ = 0;
  invalid_ = false;
}

Status ModbusManager::parse(Result& r) const {
  if (invalid_ || used_ < 5) return Unexpected;
  if (crc(rx_, used_) != 0) return BadCrc;
  if (rx_[0] != req_.unit) return Unexpected;
  if (rx_[1] == (req_.fc | 0x80) && used_ == 5 && rx_[2]) {
    r.exception = rx_[2];
    return Exception;
  }
  if (rx_[1] != req_.fc) return Unexpected;
  if (req_.fc == WriteCoil || req_.fc == WriteReg) {
    if (used_ != 8 || memcmp(rx_ + 2, tx_ + 2, 4)) return Unexpected;
    memcpy(r.data, rx_ + 2, 4);
    return Ok;
  }
  uint8_t count = req_.fc == Appliance ? req_.readWords() * 2 :
                  req_.fc <= Inputs ? (req_.value + 7)/8 : req_.value * 2;
  if (used_ != count + 5 || rx_[2] != count) return Unexpected;
  if (req_.fc != Appliance) {
    if (req_.fc <= Inputs && (req_.value % 8) &&
        (rx_[count + 2] >> (req_.value % 8))) return Unexpected;
    memcpy(r.data, rx_ + 3, count);
    return Ok;
  }
  for (uint8_t i = 0; i < req_.readWords(); ++i) r.regs[i] = get16(rx_ + 3 + 2*i);
  const uint16_t* v = r.regs;
  if (v[3] != req_.w[1] || v[0] > 1 || bool(v[0]) != bool(v[1])) return Unexpected;
  if (req_.unit == Mega && (v[9] != 0x300 || !v[11] || v[10] > 1 || v[8] > 23 ||
      v[7] > 6 || v[6] > 2 || v[2] > 10 || v[1] > 14)) return Unexpected;
  if (req_.unit == Wand && (v[1] > 8 || v[2] > 7)) return Unexpected;
  return Ok;
}

bool ModbusManager::finish(Status status, Result& r) {
  digitalWrite(Direction, LOW);
  if (status == Timeout) ++timeouts;
  if (status == BadCrc) ++crcErrors;
  if (status != Ok && status != Exception) {
    // Drain even while otherwise idle. Require a full late-reply window
    // plus a quiet bus before reusing an untagged RTU link.
    guard_ = true;
    guardAt_ = millis();
    lastUs_ = micros();
    if (retries_ && status != Internal) {
      --retries_;
      step_ = WaitGap; sinceMs_ = millis();
      used_ = 0; invalid_ = false;
      return false;
    }
  }
  step_ = Idle;
  r.status = status;
  return true;
}

bool ModbusManager::service(Result& r) {
  const uint32_t now = millis();
  if (step_ == Idle || step_ == WaitGap) {
    int budget = 48;
    while (budget-- && Serial1.available()) {
      Serial1.read();
      lastUs_ = micros();
      if (guard_) guardAt_ = now;
    }
    if (guard_ && uint32_t(now - guardAt_) >= LateGuardMs) guard_ = false;
    if (step_ == Idle) return false;
    if (uint32_t(now - sinceMs_) > LateGuardMs + ResponseMs) return finish(Internal, r);
    if (guard_ || Serial1.available() || uint32_t(micros() - lastUs_) < GapUs ||
        Serial1.availableForWrite() < txSize_) return false;
    log_.frame("RTU TX", tx_, txSize_);
    digitalWrite(Direction, HIGH);
    lastUs_ = micros();
    step_ = Enable;
  } else if (step_ == Enable) {
    if (uint32_t(micros() - lastUs_) < DriverEnableUs) return false;
    if (Serial1.write(tx_, txSize_) != txSize_) return finish(Internal, r);
    sinceMs_ = now;
    step_ = WaitTx;
  } else if (step_ == WaitTx) {
    // Same conditions as megaAVR UartClass::flush(), sampled without waiting.
    // The core clears TXCIF on each write, including writes from the DRE ISR.
    if ((HWSERIAL1->CTRLA & USART_DREIE_bm) || !(HWSERIAL1->STATUS & USART_TXCIF_bm)) {
      if (uint32_t(now - sinceMs_) >= ResponseMs) return finish(Internal, r);
      return false;
    }
    digitalWrite(Direction, LOW);
    step_ = Receive;
    sinceMs_ = now;
    lastUs_ = micros();
  } else {
    int budget = 48;
    while (budget-- && Serial1.available()) {
      const uint32_t stamp = micros();
      if (used_ && uint32_t(stamp - lastUs_) > FrameGapUs) invalid_ = true;
      lastUs_ = stamp;
      const uint8_t b = Serial1.read();
      if (used_ < sizeof(rx_)) rx_[used_++] = b;
      else invalid_ = true;
    }
    if (uint32_t(now - sinceMs_) >= ResponseMs) return finish(Timeout, r);
    if (used_ && !Serial1.available() && uint32_t(micros() - lastUs_) >= GapUs) {
      log_.frame("RTU RX", rx_, used_);
      return finish(parse(r), r);
    }
  }
  return false;
}
}
