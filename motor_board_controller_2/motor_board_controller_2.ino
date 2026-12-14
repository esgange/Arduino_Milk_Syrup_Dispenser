#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <avr/wdt.h>
#include "OperationJournal.h"
#include "Controller.h"
#include "Protocol.h"
#include "UsbConsole.h"

#if !defined(__AVR_ATmega2560__)
#error "Motor Board Controller 2 requires an Arduino Mega 2560."
#endif
// AVR core 1.8.6 supplies the timeout methods (without WIRE_HAS_TIMEOUT).
// Calling them directly below intentionally fails to build on older Wire APIs.

using namespace mbc2;

// Disable any inherited watchdog before C++ initialization. RESET and
// power restoration both start idle, regardless of bootloader reset flags.
#ifdef __AVR__
void disableEarlyWatchdog() __attribute__((naked, used, section(".init3")));
void disableEarlyWatchdog() {
  MCUSR = 0;
  wdt_disable();
}
#endif

mbc2::OperationJournal<EEPROMClass> journal(EEPROM);
class MegaHardware : public Hardware {
 public:
  uint32_t nowMs() const override { return millis(); }
  Inputs inputs() override {
    return {digitalRead(kFaultPin) == LOW,
            digitalRead(A5) == HIGH, digitalRead(A8) == HIGH};
  }
  void outputsOff() override {
    for (uint8_t i = 0; i < 22; ++i) digitalWrite(kMotorPins[i], LOW);
    digitalWrite(kRinserPin, LOW);
  }
  void outputOn(uint8_t channel) override {
    // Defence in depth: the sole output-on path always clears every other load.
    outputsOff();
    if (channel >= 1 && channel <= 22) digitalWrite(kMotorPins[channel - 1], HIGH);
    else if (channel == 23) digitalWrite(kRinserPin, HIGH);
  }
  void selectRail(bool high) override {
    digitalWrite(kRelayPin, high == kHighRailRelayLevel ? HIGH : LOW);
  }
  void setBuzzer(bool on) override {
    digitalWrite(A4, on ? HIGH : LOW);
  }
  uint16_t restoreNextId() override { return journal.restoreNextId(); }
  bool saveNextId(uint16_t next) override { return journal.saveNextId(next); }
  bool sendScale(uint8_t scale, uint8_t action, uint16_t dose, uint16_t target) {
    if (scale < 1 || scale > 2) return false;
    uint8_t bytes[scale_v2::CommandSize] = {scale_v2::Version, action};
    scale_v2::put16(bytes + 2, dose);
    scale_v2::put16(bytes + 4, target);
    bytes[6] = scale_v2::crc(bytes, 6);
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(kScaleAddresses[scale - 1]);
    Wire.write(bytes, sizeof(bytes));
    return Wire.endTransmission() == 0 && !Wire.getWireTimeoutFlag();
  }
  bool armScale(uint8_t scale, uint16_t dose, uint16_t target) override {
    return sendScale(scale, scale_v2::Arm, dose, target);
  }
  void cancelScale(uint8_t scale, uint16_t dose) override {
    sendScale(scale, scale_v2::Cancel, dose, 0);
  }
  ScaleState readScale(uint8_t scale, ScaleSample& sample) override {
    if (scale < 1 || scale > 2) return ScaleState::Unchecked;
    uint8_t bytes[scale_v2::ReplySize];
    Wire.clearWireTimeoutFlag();
    const uint8_t count = Wire.requestFrom(kScaleAddresses[scale - 1], scale_v2::ReplySize);
    const bool timeout = Wire.getWireTimeoutFlag();
    if (count != sizeof(bytes) || timeout || Wire.available() != count) {
      while (Wire.available()) Wire.read();
      if (timeout) return ScaleState::BusTimeout;
      return count ? ScaleState::InvalidReply : ScaleState::NoReply;
    }
    for (uint8_t& b : bytes) b = Wire.read();
    if (bytes[0] != scale_v2::Version || bytes[8] != scale_v2::crc(bytes, 8))
      return ScaleState::InvalidReply;
    sample.flags = bytes[1];
    sample.dose = scale_v2::get16(bytes + 2);
    sample.number = scale_v2::get16(bytes + 4);
    sample.weightX10 = scale_v2::get16(bytes + 6);
    return ScaleState::Online;
  }
};

MegaHardware hardware;
Controller controller(hardware);
RtuReceiver rtu;
UsbConsole usb(controller);
bool transmitting = false;
uint32_t txStarted = 0;
uint8_t reply[31];

static void safeOutput(uint8_t pin) {
  digitalWrite(pin, LOW);  // Preload output latch before enabling the driver.
  pinMode(pin, OUTPUT);
}

static void serviceUsbOutput() {
  uint8_t budget = 16;
  while (budget-- && usb.hasOutput() && Serial.availableForWrite()) {
    Serial.write(usb.outputByte());
    usb.consumeOutput();
  }
}

static void handleUsb() {
  uint8_t budget = 16;
  while (budget-- && usb.canReceive() && Serial.available())
    usb.feed(static_cast<char>(Serial.read()));
  usb.service();  // Includes immediate ABORT while a prior reply is draining.
}

static void handleRtu() {
  // Drain a bounded number; a continuous garbage stream cannot starve tick().
  uint8_t budget = 32;
  while (budget-- && Serial1.available()) rtu.feed(Serial1.read(), micros());
  if (!Serial1.available() && rtu.ready(micros())) {
    const size_t length = processModbus(rtu.data(), rtu.length(), reply, sizeof(reply), controller);
    rtu.reset();
    if (length) {
      if (Serial1.availableForWrite() < int(length)) {
        controller.linkFault();
        return;
      }
      digitalWrite(kRs485DirectionPin, HIGH);
      // <=31 bytes fits AVR HardwareSerial's 64-byte TX ring. No flush/delay:
      // tick(false) services stops throughout transmission. TXC1 means that
      // the final stop bit has left the UART, not merely that its ring is empty.
      Serial1.write(reply, length);
      txStarted = millis();
      transmitting = true;
    }
  }
}

void setup() {
  for (uint8_t i = 0; i < 22; ++i) safeOutput(kMotorPins[i]);
  safeOutput(kRinserPin);
  hardware.selectRail(false);  // Preload the LOW-speed level before enabling D23.
  pinMode(kRelayPin, OUTPUT);
  safeOutput(kRs485DirectionPin);
  safeOutput(kStatusPin);
  safeOutput(A4);  // Active-HIGH buzzer driver, silent until the first event.
  pinMode(kFaultPin, INPUT_PULLUP);
  pinMode(A5, INPUT); pinMode(A8, INPUT);
  safeOutput(A6); safeOutput(A9);
  digitalWrite(A6, HIGH); digitalWrite(A9, HIGH);
  Serial.begin(115200);
  Serial1.begin(kBaud, SERIAL_8N1);
  Wire.begin();
  Wire.setClock(100000);  // Standard-mode for the external CN2/CN3 cable bus.
  Wire.setWireTimeout(5000, true);
  controller.begin();
  usb.begin();
  wdt_enable(WDTO_500MS);
}

void loop() {
  // Feed only when both the foreground loop and millis() are advancing.
  static uint32_t lastFeed;
  const uint32_t now = millis();
  if (now != lastFeed) { lastFeed = now; wdt_reset(); }
  controller.tick(false);
  digitalWrite(kStatusPin, controller.busy() ? HIGH : LOW);
  if (transmitting) {
    const bool sent = UCSR1A & _BV(TXC1);
    if (!sent && millis() - txStarted < kTransmitDeadlineMs) {
      serviceUsbOutput();
      return;
    }
    digitalWrite(kRs485DirectionPin, LOW);
    transmitting = false;
    if (!sent) {
      controller.linkFault();
      rtu.reset();
      handleUsb();
      serviceUsbOutput();
      return;
    }
  }
  // AVR HardwareSerial silently drops further bytes at ring capacity. Never
  // parse the remaining fragment as a possibly different motor command.
  const int usbBytes = Serial.available(), busBytes = Serial1.available();
  if (usbBytes >= SERIAL_RX_BUFFER_SIZE - 1 || busBytes >= SERIAL_RX_BUFFER_SIZE - 1) {
    controller.linkFault();
    for (int i = 0; i < usbBytes; ++i) Serial.read();
    for (int i = 0; i < busBytes; ++i) Serial1.read();
    rtu.reset();
    if (usbBytes && usb.canReceive()) usb.feed(0);
    serviceUsbOutput();
    return;
  }
  handleRtu();
  if (!transmitting) handleUsb();  // Consume a queued ABORT before servicing starts.
  if (!transmitting && !rtu.pending()) {
    controller.tick();
  }
  serviceUsbOutput();
}
