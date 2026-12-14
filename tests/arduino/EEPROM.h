#pragma once
struct EEPROMClass {
  uint8_t memory[4096];
  EEPROMClass() { memset(memory, 0xff, sizeof(memory)); }
  uint8_t read(int p) { return memory[p]; }
  void update(int p, uint8_t value) { memory[p] = value; }
  template <class T> void get(int p, T& value) { memcpy(&value, memory + p, sizeof(T)); }
  template <class T> void put(int p, const T& value) { memcpy(memory + p, &value, sizeof(T)); }
} EEPROM;
