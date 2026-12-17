#pragma once
#include <stdint.h>
#include <cstddef>
#include <deque>
#include <string>
#include <vector>

enum { LOW, HIGH, OUTPUT, INPUT_PULLUP, FALLING, SERIAL_8N1, SERIAL_RX_BUFFER_SIZE = 64 };
extern uint64_t clockUs;
extern bool driver;
extern void (*irq)();
inline uint32_t micros() { return uint32_t(clockUs); }
inline uint32_t millis() { return uint32_t(clockUs/1000); }
inline int digitalPinToInterrupt(int n) { return n; }
inline void attachInterrupt(int, void (*fn)(), int) { irq = fn; }
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int level) { if (pin == 4) driver = level; }
inline int digitalRead(int) { return HIGH; }
enum { USART_TXCIF_bm = 0x40, USART_DREIE_bm = 0x20 };
struct Uart { uint8_t CTRLA = 0, STATUS = USART_TXCIF_bm; };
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
