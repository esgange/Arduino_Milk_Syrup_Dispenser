#include "CanManager.h"

namespace gw {
namespace {
volatile bool edge;
void signalCan() { edge = true; }
constexpr uint8_t Mode = CAN_LOOPBACK ? 0x40 : 0;
const uint8_t probe[8] = {0xa5, Mega, 3, 0, 0, 0, 1, 0};

// autowp reset() sleeps for 10 ms. Issue RESET and request the final mode
// separately so the RS485 state machine can run throughout CAN recovery.
uint8_t spi(uint8_t instruction, uint8_t reg = 0, uint8_t value = 0) {
  SPI.beginTransaction(SPISettings(SpiClock, MSBFIRST, SPI_MODE0));
  digitalWrite(CanCs, LOW);
  SPI.transfer(instruction);
  if (instruction != 0xc0) {
    SPI.transfer(reg);
    value = SPI.transfer(value);
  }
  digitalWrite(CanCs, HIGH);
  SPI.endTransaction();
  return value;
}
}
void CanManager::begin() {
  digitalWrite(CanCs, HIGH);
  pinMode(CanCs, OUTPUT);
  SPI.begin();
  pinMode(CanInt, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(CanInt), signalCan, FALLING);
  reset();
}
void CanManager::reset() {
  spi(0xc0);
  step_ = Resetting;
  since_ = millis();
}
bool CanManager::configure() {
  if ((spi(3, 0x0e) & 0xe0) != 0x80) return false;  // CANSTAT, configuration mode
  const CAN_SPEED rate = CAN_KBPS == 500 ? CAN_500KBPS :
                         CAN_KBPS == 250 ? CAN_250KBPS : CAN_125KBPS;
  if (can_.setBitrate(rate, CAN_OSC_MHZ == 8 ? MCP_8MHZ : MCP_16MHZ) != MCP2515::ERROR_OK)
    return false;
  for (uint8_t i = 0; i < 2; ++i)
    if (can_.setFilterMask(MCP2515::MASK(i), false, 0x7ff) != MCP2515::ERROR_OK) return false;
  for (uint8_t i = 0; i < 6; ++i)
    if (can_.setFilter(MCP2515::RXF(i), false, RequestId) != MCP2515::ERROR_OK) return false;
  spi(2, 0x60, 0x04);  // RXB0CTRL, rollover into RXB1
  spi(2, 0x70, 0);
  can_.clearInterrupts();
  spi(2, 0x2b, 0xa3);  // CANINTE, RX0/RX1/ERR/MERR
  spi(2, 0x0f, Mode);  // CANCTRL
  return true;
}
void CanManager::recover(const char* reason) {
  if (step_ == Ready || !lost) log_.line("MCP2515 %s | retrying", reason);
  lost += size_ + 1;
  size_ = head_ = pending_ = 0;
  rx_ = testing_ = false;
  since_ = millis();
  step_ = Offline;
}
void CanManager::service() {
  const uint32_t now = millis();
  if (step_ == Offline) {
    if (uint32_t(now - since_) >= CanRecoveryMs) reset();
    return;
  }
  if (step_ == Resetting) {
    if (uint32_t(now - since_) < 10) return;
    if (!configure()) return recover("initialization failed");
    step_ = Switching;
    since_ = millis();
    return;
  }
  if (step_ == Switching) {
    if ((spi(3, 0x0e) & 0xe0) != Mode || can_.getInterruptMask() != 0xa3) {
      if (uint32_t(now - since_) >= 20) recover("mode error");
      return;
    }
    step_ = Ready;
    log_.line("MCP2515 ready | %u kbps | %u MHz", CAN_KBPS, CAN_OSC_MHZ);
    if (CAN_LOOPBACK) {
      can_frame f = {};
      f.can_id = RequestId; f.can_dlc = 8;
      memcpy(f.data, probe, 8);
      if (can_.sendMessage(&f) != MCP2515::ERROR_OK) return recover("loopback TX failed");
      testing_ = true;
      since_ = now;
    }
  }
  if (testing_ && uint32_t(now - since_) > CanTxMs) return recover("loopback timeout");
  if (edge || digitalRead(CanInt) == LOW || uint32_t(now - checked_) >= 20) {
    edge = false;
    checked_ = now;
    const uint8_t flags = can_.getErrorFlags();
    if (flags & MCP2515::EFLG_TXBO) {
      ++busOff;
      return recover("bus off");
    }
    if (flags & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
      ++overflows;
      can_.clearRXnOVRFlags();
    }
    const uint8_t status = can_.getStatus();
    for (uint8_t i = 0; i < 3; ++i) {
      const uint8_t mask = 4U << (2*i);  // READ STATUS TX0REQ, TX1REQ, TX2REQ
      if (!(status & mask)) pending_ &= ~mask;
      else if (!(pending_ & mask)) {
        pending_ |= mask;
        pendingAt_[i] = now;
      } else if (uint32_t(now - pendingAt_[i]) >= CanTxMs) {
        return recover("no TX completion");
      }
    }
    const uint8_t ints = can_.getInterrupts();
    if (ints & MCP2515::CANINTF_ERRIF) can_.clearERRIF();
    if (ints & MCP2515::CANINTF_MERRF) can_.clearMERR();
    rx_ = (ints & 3) != 0;
  }
  if (!size_) return;
  const Frame& f = queue_[head_];
  can_frame msg = {};
  msg.can_id = ResponseId; msg.can_dlc = 8;
  memcpy(msg.data, f.data, 8);
  const MCP2515::ERROR e = can_.sendMessage(&msg);
  if (e == MCP2515::ERROR_ALLTXBUSY) {
    if (uint32_t(now - sent_) > CanTxMs) recover("TX stalled");
    return;
  }
  if (e != MCP2515::ERROR_OK) return recover("TX failed");
  // A reused mailbox starts a fresh completion interval.
  pending_ = 0;
  log_.frame("CAN TX", f.data, 8);
  head_ = (head_ + 1) % 6;
  --size_;
  sent_ = millis();
}
bool CanManager::receive(Frame& f, uint8_t& length) {
  if (!online() || !rx_) return false;
  can_frame msg = {};
  MCP2515::ERROR e = can_.readMessage(&msg);
  if (e == MCP2515::ERROR_NOMSG) { rx_ = false; return false; }
  if (e != MCP2515::ERROR_OK) { recover("RX error"); return false; }
  log_.frame("CAN RX", msg.data, msg.can_dlc);
  if (msg.can_id != RequestId) return false;  // Includes extended and RTR flags
  if (CAN_LOOPBACK) {
    if (testing_ && msg.can_dlc == 8 && !memcmp(probe, msg.data, 8)) {
      testing_ = false;
      log_.line("MCP2515 loopback passed");
    }
    return false;
  }
  length = msg.can_dlc;
  memcpy(f.data, msg.data, length);
  return true;
}
void CanManager::send(const Frame& f) {
  if (!online() || size_ == 6) { ++lost; return; }
  if (!size_) sent_ = millis();
  queue_[(head_ + size_) % 6] = f;
  ++size_;
}
}
