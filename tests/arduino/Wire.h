#pragma once
struct SimWire {
  std::deque<uint8_t> data;
  int destination = 0, address = 0;
  bool corrupt = false, legacy = false, timeout = false;
  unsigned reads[2] = {}, writes[2] = {};
  void (*receive)(int) = nullptr;
  void (*request)() = nullptr;
  void begin(int n = 0) { if (n) address = n; }
  void onReceive(void (*fn)(int)) { receive = fn; }
  void onRequest(void (*fn)()) { request = fn; }
  void clearWireTimeoutFlag() {}
  bool getWireTimeoutFlag() { return timeout; }
  void setClock(int) {}
  void setWireTimeout(int, bool) {}
  void beginTransmission(uint8_t n) { destination = n; data.clear(); }
  void write(uint8_t* p, size_t n) { data.insert(data.end(), p, p+n); }
  uint8_t endTransmission() {
    assert(destination == 0x2A || destination == 0x2B);
    ++writes[destination - 0x2A];
    if (destination != address) return 2;
    receive(data.size());
    assert(data.empty());
    return 0;
  }
  int requestFrom(int n, int) {
    assert(n == 0x2A || n == 0x2B);
    ++reads[n - 0x2A];
    if (address != n) return 0;
    data.clear();
    if (legacy) data = {0,0,0};
    else request();
    if (corrupt) data.back() ^= 1;
    return data.size();
  }
  int available() { return data.size(); }
  uint8_t read() { uint8_t v = data.front(); data.pop_front(); return v; }
} Wire;
