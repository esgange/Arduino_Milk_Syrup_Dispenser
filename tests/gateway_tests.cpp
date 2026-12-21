#include "../CAN_Modbus_Gateway/Gateway.h"
#include "../steam_wand_modbusRTU_slave/TemperatureReading.h"
#include "../CAN_Modbus_Gateway/RtuPort.h"
#include "../motor_board_controller_2/Protocol.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <string>

uint64_t clockUs;
Pins VPORTC;
Timer TCB0;
Routes PORTMUX;
ClockTrim SIGROW;
Interrupts CPUINT;
void (*irq)();
Port Serial, Serial1;
Uart uart;
SPIClass SPI;
std::deque<can_frame> incoming, outgoing;
uint8_t flags;
using Bytes = std::vector<uint8_t>;
using namespace gw;
static Bytes withCrc(Bytes src) {
  uint16_t crc = mbc2::crc16(src.data(), src.size());
  src.push_back(crc); src.push_back(crc >> 8);
  return src;
}
struct MockHardware : mbc2::Hardware {
  uint16_t next = 1;
  uint8_t scale = 0;
  uint16_t dose = 0;
  bool buzzer = false;
  uint32_t nowMs() const override { return millis(); }
  mbc2::Inputs inputs() override { return {}; }
  void outputsOff() override {}
  void outputOn(uint8_t) override {}
  void selectRail(bool) override {}
  void setBuzzer(bool on) override { buzzer = on; }
  bool armScale(uint8_t s, uint16_t id, uint16_t) override { scale = s; dose = id; return true; }
  void cancelScale(uint8_t, uint16_t) override { dose = 0; }
  uint16_t restoreNextId() override { return next; }
  bool saveNextId(uint16_t n) override { next = n; return true; }
  mbc2::ScaleState readScale(uint8_t s, mbc2::ScaleSample& sample) override {
    if (dose && scale == s) {
      sample = {0, dose, 0, 0};  // Matching scale is taring until canceled.
      return mbc2::ScaleState::Online;
    }
    return s == 2 ? mbc2::ScaleState::Online : mbc2::ScaleState::NoReply;
  }
};
struct Rig {
  Gateway gateway;
#if RS485_TX_ON_D0
  // Drive the actual timer ISR. Decode the levels on PC5 independently so
  // every RTU assertion below exercises the emitted 8N1 waveform.
  Bytes frame;
  unsigned bit = 0, ticks = 0;
  void advanceTx(unsigned cycles) {
    if (!TCB0.CTRLA) { ticks = 0; return; }
    ticks += cycles;
    while (TCB0.CTRLA && ticks > TCB0.CCMP) {
      ticks -= TCB0.CCMP + 1;
      assert(TCB0.INTCTRL && driving() && (VPORTC.DIR & PIN5_bm));
      assert(!(VPORTC.DIR & PIN4_bm));
      TCB0_INT_vect();
      if (rtu::sent()) {
        assert(!driving() && !(VPORTC.DIR & PIN5_bm) && bit == 0);
        assert(!frame.empty());
        Serial1.tx.push_back(frame);
        frame.clear();
        ticks = 0;
        return;
      }
      assert(driving());
      const bool value = VPORTC.OUT & PIN5_bm;
      if (!bit) { assert(!value); frame.push_back(0); }
      else if (bit == 9) assert(value);
      else if (value) frame.back() |= 1 << (bit - 1);
      bit = (bit + 1) % 10;
    }
  }
#endif
  MockHardware hw;
  mbc2::Controller mega;
  explicit Rig(uint64_t boot=0) : mega(hw) {
    clockUs = boot;
    incoming.clear(); outgoing.clear();
    Serial = Port(); Serial1 = Port(); uart = Uart(); flags = 0;
    gateway.begin();
#if RS485_TX_ON_D0
    assert(uart.CTRLB == USART_RXEN_bm && uart.CTRLA == (USART_LBME_bm | USART_RXCIE_bm));
    assert(PORTMUX.USARTROUTEA == HWSERIAL1_MUX);
    assert(TCB0.CCMP == (MODBUS_BAUD == 19200 ? 832 : 1666));
    assert(uart.BAUD == (MODBUS_BAUD == 19200 ? 3333 : 6667));
#endif
    mega.begin();
    run(1000);
    assert(!driving() && Serial1.tx.empty() && Serial.out.find("MCP2515 ready") != std::string::npos);
    Serial.out.clear();
  }
  void run(unsigned ms) {
    for (unsigned i=0; i<ms*10; ++i) {
#if RS485_TX_ON_D0
      advanceTx(1600);
#endif
      clockUs += 100;
      gateway.service();
      mega.tick(!driving());
    }
  }
  void usb(std::string s) {
    for (char c : s+"\n") Serial.rx.push_back(c);
    run(20);
  }
  void can(Bytes b, uint32_t id = RequestId) {
    assert(b.size() <= 8);
    can_frame f = {};
    f.can_id = id; f.can_dlc = b.size();
    std::copy(b.begin(), b.end(), f.data);
    incoming.push_back(f); irq();
  }
  void feed(const Bytes& b) {
    assert(!driving());
    for (auto c : b) Serial1.rx.push_back(c);
    run(20);
  }
  void megaReply() {
    auto& tx = Serial1.tx.back();
    uint8_t result[35];
    size_t n = mbc2::processModbus(tx.data(), tx.size(), result, sizeof(result), mega);
    assert(n);
    feed(Bytes(result, result+n));
  }
  void expect(Bytes data) {
    assert(!outgoing.empty());
    can_frame f = outgoing.front(); outgoing.pop_front();
    assert(f.can_id == ResponseId && f.can_dlc == 8);
    if (!std::equal(data.begin(), data.end(), f.data)) {
      for (auto b : f.data) fprintf(stderr, "%02X ", b);
      fprintf(stderr, "\n");
    }
    assert(std::equal(data.begin(), data.end(), f.data));
  }
};
static void generic() {
  Rig h;
  h.can({0,1,3,0,0,0,1,0}, 0x201);
  h.can({0,1,3,0,0,0,1,0}, 0x80000200);
  h.run(10); assert(Serial1.tx.empty() && outgoing.empty());
  h.can({1,1,3,0,0,0,1,0});
  h.can({2,1,4,0,0,0,1,0});
#if RS485_TX_ON_D0
  h.run(2); h.expect({2,Busy,1,4}); assert(driving());
  h.run(10);
  assert(!driving());
  assert(Serial1.tx.back() == Bytes({1,3,0,0,0,1,0x84,0x0a}));
#else
  uart.STATUS = 0;
  h.run(12); h.expect({2,Busy,1,4}); assert(driving());
  assert(Serial1.tx.back() == Bytes({1,3,0,0,0,1,0x84,0x0a}));
  uart.STATUS = USART_TXCIF_bm;
  uart.CTRLA = USART_DREIE_bm;
  h.run(1); assert(driving());
  uart.CTRLA = 0;
  h.run(1); assert(!driving());
#endif
  h.feed(withCrc({1,3,2,0x12,0x34}));
  h.expect({1,0,1,3,0x12,0x34,0,0});
  h.can({3,7,4,0,1,0,2,0}); h.run(10);
  h.feed(withCrc({7,4,4,1,2,3,4})); h.expect({3,0,7,4,1,2,3,4});
  h.can({4,7,1,0,1,0,32,0}); h.run(10);
  h.feed(withCrc({7,1,4,0x81,2,3,4})); h.expect({4,0,7,1,0x81,2,3,4});
  h.can({5,7,2,0,1,0,9,0}); h.run(10);
  h.feed(withCrc({7,2,2,5,1})); h.expect({5,0,7,2,5,1,0,0});
  for (uint8_t fc : {5,6}) {
    h.can({6,9,fc,0,1,0xff,0,0}); h.run(10);
    if (ENABLE_MODBUS_WRITES) {
      h.feed(Serial1.tx.back()); h.expect({6,0,9,fc,0,1,0xff,0});
    } else h.expect({6,Disabled,9,fc});
  }
  h.can({7,1,3,0,0,0,1,0}); h.run(10);
  h.feed(withCrc({1,0x83,2})); h.expect({7,Exception,1,3,2});
  size_t count = Serial1.tx.size();
  for (Bytes req : std::vector<Bytes>{{1,0,1,0,0,0,1,0}, {1,248,1,0,0,0,1,0},
      {1,2,1,0,0,0,33,0}, {1,2,3,0,0,0,0,0}, {1,2,4,0,0,0,3,0},
      {1,2,3,255,255,0,2,0}, {1,2,4,0,0,0,1,1}, {1,1,5,0,0,0,1,0}, {1,1,1}}) {
    h.can(req); h.run(2); h.expect({1,Invalid});
  }
  h.can({1,1,7,0,0,0,1,0}); h.run(2); h.expect({1,Unsupported});
  assert(Serial1.tx.size()==count);
}
static void recovery() {
  Rig h((uint64_t(UINT32_MAX)-1100)*1000);
  h.can({1,1,3,0,0,0,1,0}); h.run(210);
  h.expect({1,Timeout});
  h.can({2,1,3,0,0,0,1,0}); h.run(15);
  h.feed(withCrc({1,3,2,9,9})); // stale reply in quarantine
  h.run(100); assert(Serial1.tx.size()==1 && outgoing.empty());
  h.run(110); assert(Serial1.tx.size()==2);
  h.feed({1,3,2,2,2,0,0}); h.expect({2,BadCrc});
  h.run(250);
  h.can({3,1,3,0,0,0,1,0}); h.run(10);
  h.feed(withCrc({2,3,2,1,1})); h.expect({3,Unexpected});
  h.run(250);
  h.can({4,1,3,0,0,0,1,0}); h.run(10);
  h.feed(withCrc({1,3,2,1,1})); h.expect({4,0});
  flags = 0x80; irq(); h.run(2); assert(!flags);
  flags = 0x20; irq(); h.run(2); flags = 0; h.run(1050);
  h.usb("stats");
  assert(Serial.out.find("overflow=1 bus off=1") != std::string::npos);
  h.can({5,1,3,0,0,0,1,0}); h.run(10);
  h.feed(withCrc({1,3,2,2,2})); h.expect({5,0});
}
static void legacyAndValidation() {
  Rig h;
  for (uint8_t i = 0; i < 22; ++i) {
    const uint16_t id = mbc2::idFromChannel(i+1);
    for (bool legacy : {true, false}) {
      char line[48];
      snprintf(line, sizeof(line), "%strigger %u 1.2 speed", legacy ? "d." : "",
               legacy ? id : mbc2::kMotorPins[i]);
      Request r;
      assert(parseLine(line, r) && validate(r)==Ok && r.w[2]==id && r.w[3]==12 && r.w[4]==1);
    }
  }
  for (auto bad : {"trigger s16 1", "dispense m1 1 1 1 0.9", "rinse 600.1",
                   "trigger s1 1.02", "trigger 23 1", "c.clean 0 0 0", "c.off 1",
                   "c.init -1", "d.trigger 18 1", "dispense s1 10 100.1 0 1"}) h.usb(bad);
  assert(Serial1.tx.empty());
  h.usb("status"); assert(Serial1.tx.back()[5] == 15);
  h.feed(withCrc({1,0x97,3}));
  assert(Serial1.tx.back()[5] == 13);
  h.megaReply();
  assert(Serial.out.find("Legacy Mega") != std::string::npos);
  h.can({1,1,23,1,4,0,0,0}); h.run(10); h.megaReply();
  h.expect({1,0,1,23,2,1,0,1});
  h.usb("trigger milk1 1"); h.usb("abort"); h.megaReply();
  assert(get16(&Serial1.tx.back()[11])==3 && h.hw.next==1);
  h.megaReply();
  assert(h.mega.fault()==mbc2::Aborted);
}
// Test the public CAN surface independently of USB and any one host application.
static void canQueries() {
  Rig h;
  h.can({1,1,23,5,0,0,0,0}); h.run(5);
  h.expect({1,0,1,23,1,4,ENABLE_APPLIANCE_CONTROL ? 0x1c : 0,ENABLE_APPLIANCE_CONTROL ? 0xfe : 0xe2});
  h.can({2,2,23,5,0,0,0,0}); h.run(5);
  h.expect({2,0,2,23,1,2,ENABLE_APPLIANCE_CONTROL ? 0x1c : 0,ENABLE_APPLIANCE_CONTROL ? 0x3e : 0x22});
  h.can({3,1,23,6,0,0,0,0}); h.run(5);
  h.expect({3,0,1,23,0,mbc2::kSauceCount,mbc2::kMilkCount,23});
  for (uint8_t ch=1; ch<=23; ++ch) {
    h.can({ch,1,23,6,0,ch,0,0}); h.run(5);
    const uint8_t group = ch==23 ? 3 : ch<=15 ? 2 : 1;
    const uint8_t line = ch==23 ? 0 : ch<=15 ? ch : ch-15;
    h.expect({ch,0,1,23,ch,group,line,uint8_t(mbc2::idFromChannel(ch))});
  }
  for (uint8_t i=0; i<8; ++i) {
    h.can({i,1,23,7,0,i,0,0}); h.run(5);
    h.expect({i,0,1,23,0,0,0,0});
  }
  for (Bytes b : std::vector<Bytes>{{1,1,23,5,0,1,0,0}, {1,2,23,6,0,1,0,0},
        {1,1,23,6,0,24,0,0}, {1,1,23,7,0,8,0,0}, {1,1,23,5,0,0,0,1}}) {
    h.can(b); h.run(5); h.expect({1,Invalid,b[1],23});
  }
  h.can({4,1,23,7,0,1,0,0}); h.run(5); h.expect({4,0,1,23,0,0,0,5});
  assert(Serial1.tx.empty() && h.hw.next==1 && !h.hw.buzzer);
}

static void canMega() {
  Rig h;
  auto send = [&](Bytes b) {
    h.can(b); h.run(20); h.megaReply();
    if (b[3]>=10) h.megaReply();
  };
  send({1,1,23,1,0,0,0,0}); h.expect({1,0,1,23,0,0,0,0});
  send({2,1,23,1,1,0,0,0}); h.expect({2,0,1,23,0,0,0,0});
  send({3,1,23,1,2,0,0,0}); h.expect({3,0,1,23,0,1,0,0});
  send({4,1,23,1,3,0,0,0}); h.expect({4,0,1,23,3,0,1,0});
  send({5,1,23,1,4,0,0,0}); h.expect({5,0,1,23,2,1,0,1});
  send({6,1,23,4,0,0,0,0}); h.expect({6,0,1,23,0,0,0,0}); assert(h.hw.buzzer);
  h.run(500);
  send({7,1,23,11,0,1,0,10}); h.expect({7,0,1,23,0,1,2,23});
  assert(get16(&Serial1.tx.back()[11])==11 && get16(&Serial1.tx.back()[15])==10);
  send({8,1,23,3,0,0,0,0}); h.expect({8,0,1,23,8,6,6,23});
  send({9,1,23,2,0,0,0,0}); h.expect({9,0,1,23,0,0,0,0});

  for (uint8_t ch=1; ch<=22; ++ch) {
    const uint8_t id = mbc2::idFromChannel(ch);
    const uint8_t seq = h.hw.next;
    uint8_t speed = ch%2;
    h.can({10,1,23,0x8c,0,seq,id,speed}); h.run(3);
    send({10,1,23,12,0,15,0,0}); h.expect({10,0,1,23,0,1,2,ch});
    const auto& tx = Serial1.tx.back();
    assert(get16(&tx[11])==12 && get16(&tx[15])==id && get16(&tx[17])==15 && get16(&tx[19])==speed);
    send({11,1,23,3,0,0,0,0}); h.expect({11,0,1,23,8,6,6,ch});
    send({12,1,23,2,0,0,0,0}); h.expect({12,0,1,23,0,0,0,0});

    h.can({13,1,23,0x8a,0,uint8_t(seq+1),id,0}); h.run(3);
    h.can({13,1,23,0x4a,3,233,3,133}); h.run(3);
    send({13,1,23,10,3,213,0,205}); h.expect({13,0,1,23,0,1,1,ch});
    const auto& dose = Serial1.tx.back();
    assert(get16(&dose[11])==13 && get16(&dose[15])==id && get16(&dose[17])==1001 &&
           get16(&dose[19])==901 && get16(&dose[21])==981 && get16(&dose[23])==205);
    const uint8_t expectedScale = ch >= 4 && ch <= 15 ? 2 : 1;
    assert(h.hw.scale == expectedScale);
    send({17,1,23,1,3,0,0,0}); h.expect({17,0,1,23,3,0,1,expectedScale});
    send({14,1,23,1,2,0,0,0}); h.expect({14,0,1,23,0,uint8_t(seq+2),0,uint8_t(seq+1)});
    send({15,1,23,3,0,0,0,0}); h.expect({15,0,1,23,8,6,6,ch});
    send({16,1,23,2,0,0,0,0}); h.expect({16,0,1,23,0,0,0,0});
  }
}

static void wandTemperature() {
  const auto zero = wand::reading(true, 0.0f);
  const auto open = wand::reading(false, 65.0f);
  const auto hot = wand::reading(true, 65.25f);
  assert(zero.tenths == 0 && zero.flags == 3);
  assert(open.tenths == 0 && open.flags == 2);
  assert(hot.tenths == 653 && hot.flags == 3);
  assert(wand::reading(true, NAN).flags == 2);
  assert(wand::reading(true, INFINITY).flags == 2);

  Rig h;
  auto answer = [&](wand::TemperatureReading reading) {
    const auto& tx = Serial1.tx.back();
    assert(tx[0]==2 && tx[1]==23 && get16(&tx[2])==0x100 && get16(&tx[4])==7);
    assert(get16(&tx[8])==2 && get16(&tx[11])==1);
    h.feed(withCrc({2,23,14,0,0,0,0,0,0,tx[13],tx[14],
                    uint8_t(reading.tenths>>8),uint8_t(reading.tenths),0,30,
                    uint8_t(reading.flags>>8),uint8_t(reading.flags)}));
  };
  auto page = [&](wand::TemperatureReading reading, Bytes expected) {
    h.can({49,2,23,1,2,0,0,0}); h.run(20);
    answer(reading);
    h.expect(expected);
  };
  page(hot, {49,0,2,23,2,141,0,3});
  page(open,{49,0,2,23,0,0,0,2});
  page(zero,{49,0,2,23,0,0,0,3});
  page({653,0},{49,0,2,23,0,0,0,0}); // v2.4 has no validity indicator
  const auto before = Serial1.tx.size();
  h.can({50,2,23,1,3,0,0,0}); h.run(5); h.expect({50,Invalid,2,23});
  assert(Serial1.tx.size()==before);

  for (auto value : {zero, open, wand::TemperatureReading{651,0}}) {
    Serial.out.clear();
    h.usb("c.status"); answer(value);
    const char* text = value.flags==3 ? "0.0 C" : value.flags==2 ? "invalid/open" : "unknown";
    assert(Serial.out.find(std::string("temperature=")+text)!=std::string::npos);
  }
  Serial.out.clear();
  h.usb("c.status");
  h.feed(withCrc({2,0x97,3}));
  h.run(20);  // Allow the six-word status retry to finish sending at 9600 baud.
  const auto& tx = Serial1.tx.back();
  assert(tx[5]==6 && get16(&tx[11])==1);
  h.feed(withCrc({2,23,12,0,0,0,0,0,0,tx[13],tx[14],0,0,0,0}));
  assert(Serial.out.find("temperature=unknown")!=std::string::npos);
  page({0,1},{49,Unexpected,2,23});
}

static void canWand() {
  Rig h;
  auto send = [&](Bytes b, std::vector<uint16_t> words, uint8_t error, uint8_t state) {
    h.can(b); h.run(20);
    const auto& tx = Serial1.tx.back();
    assert(tx[0]==2 && tx[1]==23 && tx[5]==6 && tx[9]==words.size()+1);
    for (size_t i=0; i<words.size(); ++i)
      assert(get16(&tx[11+2*(i ? i+1 : 0)])==words[i]);
    h.feed(withCrc({2,23,12,0,uint8_t(error!=0),0,error,0,state,tx[13],tx[14],2,139,0,30}));
    if (b[3]==1 && b[4]==1) h.expect({b[0],0,2,23,2,139,0,30});
    else h.expect({b[0],0,2,23,error,state,0,0});
  };
  send({1,2,23,1,0,0,0,0},{1},0,0);
  send({2,2,23,1,1,0,0,0},{1},0,0);
  send({3,2,23,10,0,15,0,0},{10,15},0,1);
  send({4,2,23,3,0,0,0,0},{3},8,6);
  send({5,2,23,2,0,0,0,0},{2},0,0);
  send({6,2,23,11,2,139,0,200},{11,651,200},0,1);
  send({7,2,23,4,0,0,0,0},{4},0,7);
  h.can({8,2,23,0x8c,0,10,0,20}); h.run(3);
  send({8,2,23,12,0,30,0,0},{12,10,20,30},0,1);
}

static void devices() {
  Rig h;
  h.usb("list"); h.usb("help"); assert(Serial1.tx.empty());
  h.usb("status"); h.megaReply();
  assert(Serial.out.find("Sauce scale=online | Milk scale=no reply") != std::string::npos);
  h.usb("beep"); h.megaReply(); assert(h.hw.buzzer);
  h.usb("dispense sauce4 100 90 98 20.5");
  h.megaReply(); assert(get16(Serial1.tx.back().data()+11)==DoseTenths);
  h.megaReply(); assert(h.hw.scale == 2 && h.hw.next == 2);
  h.usb("abort"); h.megaReply(); assert(h.mega.fault()==mbc2::Aborted);
  h.usb("d.clear"); h.megaReply(); assert(h.mega.fault()==mbc2::None);
  h.can({3,1,23,1,2,0,0,0}); h.run(10); h.megaReply();
  h.expect({3,0,1,23,0,2,0,0});
  h.can({4,1,23,0x8a,0,2,24,0});
  h.can({4,1,23,0x4a,3,232,3,132}); h.run(5);
  h.can({4,1,23,10,3,212,0,200}); h.run(10);
  h.megaReply();
  auto tx = Serial1.tx.back();
  assert(get16(&tx[11])==10 && get16(&tx[15])==24 && get16(&tx[23])==20);
  h.megaReply(); h.expect({4,0,1,23,0,1,1,4});
  h.can({5,1,23,3,0,0,0,0}); h.run(10); h.megaReply(); h.expect({5,0,1,23,8,6,6,4});
  h.can({6,1,23,2,0,0,0,0}); h.run(10); h.megaReply(); h.expect({6,0});
  h.can({7,1,23,11,0,2,0,20}); h.run(10); h.megaReply();
  h.expect({7,Unexpected}); assert(h.hw.next == 3);
  h.can({8,1,23,0x8c,0,3,11,1}); h.run(400); h.expect({8,Invalid});
  h.can({9,1,23,0x8c,0,3,11,1});
  h.can({9,1,23,12,0,20,0,0}); h.run(10); h.megaReply(); h.megaReply();
  h.expect({9,0,1,23,0,1,2,16});
  h.mega.begin(); h.run(510); h.usb("status"); h.megaReply();
  const size_t before = Serial1.tx.size();
  h.usb("rinse 1"); assert(Serial1.tx.size()==before);
  h.usb("clear"); h.megaReply();
  h.usb("rinse 1"); h.megaReply();
  size_t sent = Serial1.tx.size();
  h.run(1100); h.usb("rinse 1");
  assert(sent == Serial1.tx.size()); // lost start response, never replay
}
static void cleaner() {
  Rig h;
  auto check = [&](std::vector<uint16_t> words) {
    auto tx = Serial1.tx.back();
    assert(tx[0]==2 && tx[1]==23 && tx[5]==6 && tx[9]==words.size()+1);
    for (size_t i=0; i<words.size(); ++i)
      assert(get16(&tx[11 + 2*(i ? i+1 : 0)]) == words[i]);
    h.feed(withCrc({2,23,12,0,0,0,0,0,uint8_t(words[0]>=10),tx[13],tx[14],0,221,0,0}));
  };
  h.usb("c.init 5"); check({10,50});
  h.usb("c.abort"); check({3});
  h.usb("c.clear"); check({2});
  h.usb("c.off"); check({4});
  h.usb("c.froth 65.5 60"); check({11,655,600});
  h.usb("c.clean 1 2 3"); check({12,10,20,30});
  h.can({10,2,23,0x8c,0,10,0,20}); h.can({10,2,23,12,0,30,0,0});
  h.run(15); check({12,10,20,30}); h.expect({10,0,2,23,0,1,0,0});
}
#if RS485_TX_ON_D0
static void txStopAndCancel() {
  Rig h;
  uint8_t payload[MaxRequestBytes] = {};
  assert(!rtu::send(payload, 0) && !rtu::canSend(MaxRequestBytes + 1));
  for (unsigned pass=0; pass<10; ++pass) {
    for (unsigned i=0; i<sizeof(payload); ++i) payload[i] = pass*sizeof(payload) + i;
    digitalWrite(Direction,HIGH);
    assert(rtu::send(payload,sizeof(payload)) && !rtu::canSend(1));
    h.advanceTx((TCB0.CCMP+1)*10*sizeof(payload));
    assert(driving() && !rtu::sent() && (VPORTC.OUT & PIN5_bm));
    h.advanceTx(TCB0.CCMP+1);
    assert(rtu::sent() && !driving() && Serial1.tx.back()==Bytes(payload,payload+sizeof(payload)));
  }
  // A stalled timer must not leave the transceiver driving the bus.
  h.can({33,1,3,0,0,0,1,0}); h.run(1);
  assert(driving());
  clockUs += 201000;
  h.gateway.service();
  assert(!driving() && rtu::sent() && !TCB0.INTCTRL && !(VPORTC.DIR & PIN5_bm));
  h.run(3); h.expect({33,Internal});
}
#endif
int main() {
  if (CAN_LOOPBACK) {
    Log log;
    CanManager can(log);
    can.begin(); clockUs += 11000; can.service(); can.service();
    Frame f; uint8_t n;
    assert(!can.receive(f,n));
    for (int i=0;i<10;++i) log.drain();
    assert(Serial.out.find("loopback passed")!=std::string::npos && Serial1.tx.empty());
  } else if (READ_RETRIES) {
    Rig h;
    h.can({1,1,3,0,0,0,1,0}); h.run(460);
    assert(Serial1.tx.size()==2);
    h.feed(withCrc({1,3,2,0,1})); h.expect({1,0});
    h.can({2,1,6,0,1,0,2,0}); h.run(1000);
    h.expect({2,Timeout}); assert(Serial1.tx.size()==3);
  } else {
#if RS485_TX_ON_D0
    txStopAndCancel();
#endif
    generic(); recovery(); canQueries(); wandTemperature();
    if (ENABLE_APPLIANCE_CONTROL) { devices(); cleaner(); legacyAndValidation(); canMega(); canWand(); }
    else {
      Rig h; h.usb("rinse 2"); h.usb("c.off");
      h.can({1,1,23,3,0,0,0,0}); h.run(5);
      assert(Serial1.tx.empty()); h.expect({1,Disabled});
    }
  }
  puts("Gateway simulation passed");
}
