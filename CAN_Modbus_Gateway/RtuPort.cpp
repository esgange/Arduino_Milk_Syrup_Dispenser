#include "RtuPort.h"
#include "config.h"
#include <Arduino.h>

#if RS485_TX_ON_D0

// Nano Every D0 = PC5 (DI), D1 = PC4 (RO), D4 = PC6 (DE and /RE).
// USART1 one-wire mode routes its receiver to PC4. Keep TXEN off and PC4
// as an input even at startup. Serial1.begin() would briefly drive RO.
#if defined(ARDUINO) && (!defined(__AVR_ATmega4809__) || !defined(ARDUINO_AVR_NANO_EVERY))
#error "D0 transmit mode requires the Nano Every ATmega4809"
#endif
static_assert(gw::Direction == 4 && F_CPU == 16000000UL, "Check PORTC and clock");
static_assert(MODBUS_BAUD == 19200UL || MODBUS_BAUD == 9600UL, "Unsupported D0 baud rate");

namespace {
// Each symbol is start (0), eight data bits LSB first and stop (1).
// The stop bit also acts as a sentinel, so no bit counter is necessary.
volatile uint16_t symbols[gw::MaxRequestBytes];
volatile uint16_t bits;
volatile uint8_t indexTx, countTx;

inline void stopTimer() {
  TCB0.INTCTRL = 0;
  TCB0.CTRLA = 0;
  TCB0.INTFLAGS = TCB_CAPT_bm;
  VPORTC.DIR &= ~PIN5_bm;  // Release DI before enabling the receiver.
  VPORTC.OUT &= ~PIN6_bm;
}
}

// One interrupt per bit, only while sending. No busy waits, SPI or logging.
// The tick after the last stop bit is the earliest safe turnaround time.
ISR(TCB0_INT_vect) {
  TCB0.INTFLAGS = TCB_CAPT_bm;
  uint16_t shift = bits;
  if (!shift) {
    if (indexTx == countTx) {
      stopTimer();
      return;
    }
    shift = symbols[indexTx++];
  }
  if (shift & 1) VPORTC.OUT |= PIN5_bm;
  else VPORTC.OUT &= ~PIN5_bm;
  bits = shift >> 1;
}
#endif

namespace gw {
namespace rtu {
void begin() {
  digitalWrite(Direction, LOW);
  pinMode(Direction, OUTPUT);
#if RS485_TX_ON_D0
  pinMode(0, INPUT_PULLUP);
  pinMode(1, INPUT_PULLUP);
  PORTMUX.USARTROUTEA = (PORTMUX.USARTROUTEA & ~PORTMUX_USART1_gm) | HWSERIAL1_MUX;
  // Match Arduino megaAVR's clock compensation on the 16 MHz Nano Every.
  int32_t baud = ((8UL * F_CPU / MODBUS_BAUD) + 1) / 2;
  baud += baud * int8_t(SIGROW.OSC16ERR5V) / 1024;
  HWSERIAL1->BAUD = uint16_t(baud);
  HWSERIAL1->CTRLC = SERIAL_8N1;
  HWSERIAL1->CTRLA = USART_LBME_bm | USART_RXCIE_bm;
  HWSERIAL1->CTRLB = USART_RXEN_bm;

  // Reserve TCB0 (D6 PWM) for transmission. Core millis/micros use TCB3.
  stopTimer();
  TCB0.CTRLB = TCB_CNTMODE_INT_gc;
  TCB0.EVCTRL = 0;
  TCB0.CCMP = uint16_t((baud + 2) / 4 - 1);
  CPUINT.LVL1VEC = TCB0_INT_vect_num;
#else
  Serial1.begin(MODBUS_BAUD, SERIAL_8N1);
#endif
}

bool canSend(uint8_t size) {
#if RS485_TX_ON_D0
  return size && size <= MaxRequestBytes && sent();
#else
  return Serial1.availableForWrite() >= size;
#endif
}

bool send(const uint8_t* data, uint8_t size) {
#if RS485_TX_ON_D0
  if (!canSend(size)) return false;
  for (uint8_t i = 0; i < size; ++i) symbols[i] = 0x200U | (uint16_t(data[i]) << 1);
  indexTx = 0;
  countTx = size;
  bits = 0;
  VPORTC.OUT |= PIN5_bm;
  VPORTC.DIR |= PIN5_bm;
  TCB0.CNT = 0;
  TCB0.INTFLAGS = TCB_CAPT_bm;
  TCB0.INTCTRL = TCB_CAPT_bm;
  TCB0.CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;
  return true;
#else
  return Serial1.write(data, size) == size;
#endif
}

bool sent() {
#if RS485_TX_ON_D0
  return !(TCB0.CTRLA & TCB_ENABLE_bm);
#else
  return !(HWSERIAL1->CTRLA & USART_DREIE_bm) && (HWSERIAL1->STATUS & USART_TXCIF_bm);
#endif
}

void release() {
#if RS485_TX_ON_D0
  stopTimer();
#else
  digitalWrite(Direction, LOW);
#endif
}
}
}
