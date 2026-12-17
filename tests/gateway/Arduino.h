#pragma once
#include <stdint.h>
#include <cstddef>
#include <deque>
#include <string>
#include <vector>

enum { LOW, HIGH, OUTPUT, INPUT_PULLUP, FALLING, SERIAL_8N1, SERIAL_RX_BUFFER_SIZE = 64 };
extern uint64_t clockUs;
#define F_CPU 16000000UL
#define ISR(name) void name()
void TCB0_INT_vect();
enum { PIN4_bm=16, PIN5_bm=32, PIN6_bm=64, PORTMUX_USART1_gm=12, HWSERIAL1_MUX=4,
       TCB_CAPT_bm=1, TCB_ENABLE_bm=1, TCB0_INT_vect_num=12, TCB_CNTMODE_INT_gc=0,
       TCB_CLKSEL_CLKDIV1_gc=0, USART_LBME_bm=8, USART_RXCIE_bm=128, USART_RXEN_bm=128 };
struct Pins { uint8_t DIR=0, OUT=0; };
struct Timer {
  uint8_t INTCTRL=0, CTRLA=0, CTRLB=0, INTFLAGS=0, EVCTRL=0;
  uint16_t CNT=0, CCMP=0;
};
struct Routes { uint8_t USARTROUTEA=0; };
struct ClockTrim { int8_t OSC16ERR5V=0; };
struct Interrupts { uint8_t LVL1VEC=0; };
extern Timer TCB0;
extern Pins VPORTC;
extern Routes PORTMUX;
extern ClockTrim SIGROW;
extern Interrupts CPUINT;
inline bool driving() { return VPORTC.OUT & PIN6_bm; }
extern void (*irq)();
inline uint32_t micros() { return uint32_t(clockUs); }
inline uint32_t millis() { return uint32_t(clockUs/1000); }
inline int digitalPinToInterrupt(int n) { return n; }
inline void attachInterrupt(int, void (*fn)(), int) { irq = fn; }
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int level) {
  if (pin != 4) return;
  if (level) VPORTC.OUT |= PIN6_bm;
  else VPORTC.OUT &= ~PIN6_bm;
}
inline int digitalRead(int) { return HIGH; }
enum { USART_TXCIF_bm = 0x40, USART_DREIE_bm = 0x20 };
struct Uart {
  uint8_t CTRLA = 0, CTRLB = 0, CTRLC = 0, STATUS = USART_TXCIF_bm;
  uint16_t BAUD = 0;
};
extern Uart uart;
#define HWSERIAL1 (&uart)
struct Port {
  std::deque<uint8_t> rx;
  std::string out;
  std::vector<std::vector<uint8_t>> tx;
  void begin(uint32_t,int=0) {}
  int availableForWrite() { return 63; }
  int available() { return rx.size(); }
  int read() { int v = rx.front(); rx.pop_front(); return v; }
  void write(uint8_t b) { out += char(b); }
  size_t write(const uint8_t* bytes, size_t n) {
    tx.emplace_back(bytes, bytes+n);
    return n;
  }
};
extern Port Serial, Serial1;
