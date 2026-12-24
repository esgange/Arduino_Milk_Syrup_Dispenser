#pragma once
#include <cassert>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>
#include <string>
#include <math.h>
using byte = uint8_t;
constexpr int LOW=0, HIGH=1;
enum { INPUT=0, OUTPUT=1, INPUT_PULLUP=2, A0=54, A1,A2,A3,A4,A5,A6,A7,A8,A9,
       SERIAL_8N1=5, TXC1=6, WDRF=3 };
#define _BV(n) (1U << (n))
#define SERIAL_RX_BUFFER_SIZE 64
#define F(text) text
uint8_t UCSR1A = _BV(TXC1);
struct ResetController { uint8_t RSTFR; } RSTCTRL;
uint32_t now;
uint32_t millis() { return now; }
uint32_t micros() { return now * 1000; }
void noInterrupts() {}
void interrupts() {}
void delayMicroseconds(int) {}
int pinModes[100] = {};
void pinMode(int pin,int mode) { pinModes[pin] = mode; }
struct Port {
  std::deque<uint8_t> input;
  std::string output;
  void begin(int,int=0) {}
  void send(std::string s) { for (char ch : s) input.push_back(ch); }
  int available() { return input.size(); }
  int read() { auto b = input.front(); input.pop_front(); return b; }
  int availableForWrite() { return 63; }
  void write(char c) { output += c; }
  void write(uint8_t*, size_t) {}
  void flush() {}
  void print(float, int) {}
  void println() {}
  template <typename T> void print(T) {}
  template <typename T> void println(T) {}
} Serial, Serial1;
