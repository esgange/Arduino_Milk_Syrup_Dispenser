#include <Arduino.h>
#include <Wire.h>
#include "Controller.h"
#include "Protocol.h"
#include "UsbConsole.h"

#if !defined(__AVR_ATmega2560__)
#error "Motor Board Controller 2 requires an Arduino Mega 2560."
#endif
// AVR core 1.8.6 supplies the timeout methods (without WIRE_HAS_TIMEOUT).
// Calling them directly below intentionally fails to build on older Wire APIs.

using namespace mbc2;

class MegaHardware : public Hardware {
 public:
  uint32_t nowMs() const override { return millis(); }
  Inputs inputs() override {
    return {digitalRead(kFaultPin) == LOW,
            digitalRead(A5) == HIGH || digitalRead(A8) == HIGH};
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
  bool armScale(uint8_t scale, uint16_t target) override {
    if (scale < 1 || scale > 2) return false;
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(kScaleAddresses[scale - 1]);
    Wire.write('R');
    Wire.write(static_cast<uint8_t>(target));
    Wire.write(static_cast<uint8_t>(target >> 8));
    const uint8_t result = Wire.endTransmission();
    return result == 0 && !Wire.getWireTimeoutFlag();
  }
  bool readScale(uint8_t scale, ScaleSample& sample) override {
    if (scale < 1 || scale > 2) return false;
    Wire.clearWireTimeoutFlag();
    const uint8_t count = Wire.requestFrom(kScaleAddresses[scale - 1], uint8_t(3));
    if (count != 3 || Wire.getWireTimeoutFlag()) {
      while (Wire.available()) Wire.read();
      return false;
    }
    const uint8_t hit = Wire.read();
    const uint8_t lo = Wire.read(), hi = Wire.read();
    if (hit > 1) return false;
    sample.hit = hit != 0;
    sample.weightX10 = lo | (uint16_t(hi) << 8);
    return true;
  }
};

MegaHardware hardware;
Controller controller(hardware);
RtuReceiver rtu;
UsbConsole usb(controller);
bool transmitting = false;
uint8_t reply[27];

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
      digitalWrite(kRs485DirectionPin, HIGH);
      // <=27 bytes fits AVR HardwareSerial's 64-byte TX ring. No flush/delay:
      // tick(false) services stops throughout transmission. TXC1 means that
      // the final stop bit has left the UART, not merely that its ring is empty.
      Serial1.write(reply, length);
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
  safeOutput(A4);  // Buzzer left silent: direct-drive current is not qualified.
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
}

void loop() {
  controller.tick(false);
  digitalWrite(kStatusPin, controller.busy() ? HIGH : LOW);
  if (transmitting) {
    if (UCSR1A & _BV(TXC1)) {
      digitalWrite(kRs485DirectionPin, LOW);
      transmitting = false;
    }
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
