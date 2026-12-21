#include "Controller.h"
#include "Protocol.h"
#include "OperationJournal.h"
#include "UsbConsole.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include <random>
#include <string>

using namespace mbc2;
struct Fake : Hardware {
  uint32_t now = 0, offAt = 0, relayAt = 0, readDelay = 0;
  uint8_t active = 0, armedScale = 0;
  uint16_t armedTarget = 0;
  unsigned starts = 0, relays = 0, reads = 0;
  bool high = false, armOk = true, readOk = true, faultDuringRead = false;
  bool scaleActive = false;
  uint32_t armedAt = 0, readyAfterMs = 3000;
  ScaleState connections[2] = {ScaleState::Online, ScaleState::Online};
  unsigned probes[2] = {};
  bool sounding = false;
  unsigned pulses = 0;
  void setBuzzer(bool on) override {
    assert(on != sounding);
    assert(!on || !active);
    sounding = on;
    if (on) ++pulses;
  }
  Inputs input = {};
  ScaleSample sample = {0, 0, 0, scale_v2::Valid};
  uint16_t next = 1;
  bool frozen = false, saveOk = true;
  unsigned cancels = 0, saves = 0;
  uint16_t restoreNextId() override { return next; }
  bool saveNextId(uint16_t id) override {
    assert(!active);
    if (!saveOk) return false;
    next = id;
    ++saves;
    return true;
  }
  uint32_t nowMs() const override { return now; }
  Inputs inputs() override { return input; }
  void outputsOff() override {
    if (active) offAt = now;  // Repeated OFF writes do not restart motor coast.
    active = 0;
  }
  void outputOn(uint8_t ch) override {
    assert(ch >= 1 && ch <= 23);
    assert(active == 0);
    assert(now - relayAt >= kRelaySettleMs);
    assert(!input.motorFault && !input.leak1 && !input.leak2);
    active = ch; ++starts;
  }
  void selectRail(bool h) override {
    assert(active == 0);
    assert(now - offAt >= kMotorOffBeforeRelayMs);
    high = h; relayAt = now; ++relays;
  }
  void cancelScale(uint8_t scale, uint16_t dose) override {
    assert(!active && scale == armedScale && dose != 0); ++cancels;
    scaleActive = false;
  }
  bool armScale(uint8_t scale, uint16_t dose, uint16_t target) override {
    sample.dose = dose;
    armedAt = now;
    scaleActive = armOk;
    assert(active == 0);
    armedScale = scale; armedTarget = target; return armOk;
  }
  ScaleState readScale(uint8_t scale, ScaleSample& s) override {
    if (!scaleActive) {
      assert(!active && scale >= 1 && scale <= 2);
      ++probes[scale - 1];
      s = {};
      return connections[scale - 1];
    }
    assert(scale == armedScale);
    ++reads; now += readDelay;
    if (faultDuringRead) input.motorFault = true;
    if (!readOk) return ScaleState::NoReply;
    if (now - armedAt < readyAfterMs) {
      s = {0, sample.dose, 0, 0};
      return ScaleState::Online;
    }
    if (!frozen) ++sample.number;
    s = sample; return ScaleState::Online;
  }
};
struct Rig {
  Fake hw;
  Controller c;
  explicit Rig(bool enabled = true, uint32_t boot = 0) : c(hw, enabled) {
    hw.now = hw.offAt = hw.relayAt = boot;
    c.begin(); advance(500);
  }
  void advance(uint32_t ms, bool io = true) {
    for (uint32_t i = 0; i < ms; ++i) { ++hw.now; c.tick(io); }
  }
};
static Command cmd(uint16_t op) { Command c; c.opcode = op; return c; }
static Command trigger(uint16_t id = 11, uint16_t duration = 10, bool high = false) {
  Command c = cmd(Trigger); c.motorId = id; c.durationX10 = duration; c.flags = high; return c;
}
static Command dispense(uint16_t id = 11) {
  Command c = cmd(Dispense); c.motorId = id; c.targetX10 = 1000;
  c.slowPctX10 = 500; c.softPctX10 = 500; c.timeoutX10 = 100; return c;
}
static Command rinse() { Command c = cmd(Rinse); c.durationX10 = 10; return c; }
static void startDispense(Rig& r) {
  assert(r.c.execute(dispense()) == None);
  r.advance(3250);
  assert(r.hw.active == 16 && r.hw.high);
}
static void testMapping() {
  const uint8_t expected[] = {2,3,4,5,6,7,8,9,10,11,12,25,27,29,31,33,35,37,39,41,43,45};
  assert(memcmp(expected, kMotorPins, sizeof(expected)) == 0);
  const uint16_t ids[] = {21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,11,12,13,14,15,16,17};
  for (uint16_t id : {0, 10, 18, 19, 20, 36, 47, 65535}) assert(channelFromId(id) == 0);
  assert(idFromChannel(0) == 0 && idFromChannel(23) == 0 && kRinserPin == 49);
  for (uint8_t ch = 1; ch <= 22; ++ch) {
    const uint16_t id = ids[ch - 1];
    assert(channelFromId(id) == ch && idFromChannel(ch) == id);
    const bool sauce = ch <= 15;
    const std::string name = sauce ? "Sauce" + std::to_string(ch) : "Milk" + std::to_string(ch - 15);
    Command c;
    assert(parseCli(("trigger " + name + " 1").c_str(), c) && c.motorId == id);
    assert(parseCli(("trigger " + std::to_string(expected[ch - 1]) + " 1").c_str(), c));
    assert(c.motorId == id);
    Rig r; assert(r.c.execute(c) == None);
    r.advance(150); assert(r.hw.active == ch);
    Rig dose; assert(dose.c.execute(dispense(id)) == None);
    const bool sauceScale = ch >= 4 && ch <= 15;
    assert(dose.hw.armedScale == (sauceScale ? 2 : 1));
    assert(kScaleAddresses[dose.hw.armedScale - 1] == (sauceScale ? 0x2B : 0x2A));
    uint16_t result[11];
    dose.c.result(None, 0, result);
    assert(result[6] == dose.hw.armedScale && result[8] == ch);
    dose.advance(3250); assert(dose.hw.active == ch);
    dose.hw.sample.weightX10 = 1000;
    dose.advance(600);
    assert(!dose.hw.active && !dose.c.busy() && !dose.c.fault() && dose.hw.cancels == 1);
  }
}
static void testCommissioningAndValidation() {
  assert(kHardwareCommissioned);  // Requested motor-enabled deployment.
  // Exercise the production constructor default, not only the explicit test override.
  Fake deployedHardware;
  Controller deployed(deployedHardware);
  deployed.begin();
  deployedHardware.now = kHealthyBeforeClearMs;
  deployed.tick();
  uint16_t deployedResult[11];
  deployed.result(None, 0, deployedResult);
  assert(deployedResult[10] == 1);
  assert(deployed.execute(trigger()) == None);
  deployedHardware.now += kMotorOffBeforeRelayMs;
  deployed.tick();
  deployedHardware.now += kRelaySettleMs;
  deployed.tick();
  assert(deployedHardware.active == 16);
  assert(deployed.execute(cmd(Abort)) == Aborted && !deployedHardware.active);
  // The optional locked configuration remains tested independently.
  Rig locked(false);
  for (const auto& c : {trigger(), rinse(), dispense()}) assert(locked.c.execute(c) == HardwareLocked);
  assert(!locked.hw.active && !locked.hw.starts && !locked.hw.relays && !locked.hw.armedTarget);
  assert(locked.c.execute(cmd(Status)) == None);
  Rig r;
  assert(r.c.execute(trigger(18)) == BadArgs);
  assert(r.c.execute(trigger(11, 0)) == BadArgs);
  assert(r.c.execute(trigger(11, 6001)) == BadArgs);
  auto c = trigger(); c.flags = 2; assert(r.c.execute(c) == BadArgs);
  c = dispense(); c.targetX10 = 9991; assert(r.c.execute(c) == BadArgs);
  c = dispense(); c.timeoutX10 = 0; assert(r.c.execute(c) == BadArgs);
  c = dispense(); c.timeoutX10 = 6001; assert(r.c.execute(c) == BadArgs);
  c = dispense(); c.softPctX10 = 1001; assert(r.c.execute(c) == BadArgs);
  c = dispense(); c.slowPctX10 = 1001; assert(r.c.execute(c) == BadArgs);
  assert(r.c.execute(cmd(99)) == InvalidCommand);
  assert(!r.hw.starts && r.hw.high && r.hw.relays == 1);  // No accepted command.
}
static void testInterlockAndTiming() {
  Rig idle;
  assert(idle.c.execute(cmd(Abort)) == Aborted);
  assert(idle.c.phase() == Phase::Fault && !idle.c.busy());
  assert(idle.c.execute(cmd(Status)) == Aborted);
  for (const auto& start : {trigger(), rinse(), dispense()})
    assert(idle.c.execute(start) == Aborted);
  assert(!idle.hw.starts && !idle.hw.high && idle.hw.relays == 2 && !idle.hw.armedTarget);
  assert(idle.c.execute(cmd(Clear)) == None && idle.c.phase() == Phase::Idle);
  assert(idle.c.execute(cmd(Status)) == None && !idle.hw.active);
  Rig abortAtStart;
  assert(abortAtStart.c.execute(trigger()) == None);
  abortAtStart.advance(100);  // Relay changed; the output start is now pending.
  abortAtStart.hw.now += 50;  // Start is due, but the next event is ABORT.
  assert(abortAtStart.c.execute(cmd(Abort)) == Aborted);
  assert(abortAtStart.hw.starts == 0 && abortAtStart.c.fault() == Aborted);
  for (const auto& initial : {trigger(), rinse(), dispense()}) {
    Rig r; assert(r.c.execute(initial) == None);
    for (const auto& other : {trigger(12), rinse(), dispense(), cmd(Clear)})
      assert(r.c.execute(other) == Busy);
    assert(r.c.execute(cmd(Abort)) == Aborted);
    r.advance(10000); assert(!r.hw.active && r.c.fault() == Aborted);
  }
  Rig r; assert(r.c.execute(trigger(35, 10, true)) == None);
  r.advance(99); assert(r.hw.relays == 1 && r.hw.high && !r.hw.active);
  r.advance(1); assert(r.hw.relays == 1 && !r.hw.active && r.hw.high);
  r.advance(49); assert(!r.hw.active);
  r.advance(1); assert(r.hw.active == 15);
  r.advance(999); assert(r.hw.active == 15);
  r.advance(1); assert(!r.hw.active && !r.c.busy() && r.hw.high);
  assert(r.c.execute(trigger(11, 1, false)) == None);
  r.advance(100); assert(!r.hw.high && !r.hw.active);
  r.advance(50); assert(r.hw.active == 16);
  r.advance(100); assert(!r.hw.active);
}
static void testFaultsEveryPhase() {
  for (const auto& operation : {trigger(), rinse(), dispense()}) {
    for (uint32_t after : {0u, 50u, 125u, 200u, 3100u, 3225u, 3300u}) {
      for (bool leak : {false, true}) {
        Rig r; assert(r.c.execute(operation) == None); r.advance(after);
        const unsigned starts = r.hw.starts;
        r.hw.input = {!leak, leak, false}; r.c.tick();
        assert(r.c.fault() == None && r.hw.starts == starts);
        r.advance(leak ? 3000 : 1000);
        // Timed runs that cannot start still expire at their original deadline.
        const bool timedOut = operation.opcode != Dispense && after < 150 && (leak || after != 0);
        const Error expected = timedOut ? Timeout : leak ? LeakFault : MotorFault;
        assert(!r.hw.active && r.c.fault() == expected);
        assert(r.c.execute(trigger()) == expected);
        assert(r.c.execute(cmd(Clear)) == expected);
        r.advance(6000); assert(r.hw.starts == starts && !r.hw.active);
        r.hw.input = {}; r.c.tick();
        assert(r.c.execute(cmd(Clear)) == NotReady);
        r.advance(499); assert(r.c.execute(cmd(Clear)) == NotReady);
        r.advance(1); assert(r.c.execute(cmd(Clear)) == None);
        assert(r.c.fault() == None && !r.hw.active);
      }
    }
  }
}
static void testFaultDebounce() {
  for (uint32_t boot : {0u, UINT32_MAX - 1250u}) {
    for (int source = 0; source < 3; ++source) {
      const Inputs asserted = {source == 0, source == 1, source == 2};
      const uint32_t limit = source == 0 ? 1000 : 3000;
      Rig r(true, boot);
      assert(r.c.execute(trigger(11, 150)) == None);
      r.advance(150); assert(r.hw.active == 16);
      const unsigned pulses = r.hw.pulses;
      // Two nearly full pulses separated by a single healthy sample.
      for (int i = 0; i < 2; ++i) {
        r.hw.input = asserted; r.c.tick(false);
        r.advance(limit - 1);
        assert(r.hw.active == 16 && r.c.execute(cmd(Status)) == None);
        r.hw.input = {}; r.c.tick();
        r.advance(1); assert(r.c.fault() == None && r.hw.pulses == pulses);
      }
      r.hw.input = asserted; r.c.tick();
      r.advance(limit - 1, false);
      assert(r.hw.active == 16 && r.c.fault() == None && r.hw.pulses == pulses);
      r.advance(1, false);
      assert(r.c.fault() == (source == 0 ? MotorFault : LeakFault));
      assert(!r.hw.active && r.hw.sounding && r.hw.starts == 1);
      r.hw.input = {}; r.c.tick(); r.advance(499);
      assert(r.c.execute(cmd(Clear)) == NotReady);
      r.advance(1); assert(r.c.execute(cmd(Clear)) == None);
    }
  }
  // One sensor can clear while the other's independent interval is in progress.
  Rig overlap;
  overlap.hw.input.leak1 = true; overlap.c.tick(); overlap.advance(2000);
  overlap.hw.input.leak2 = true; overlap.c.tick(); overlap.advance(900);
  overlap.hw.input.leak1 = false; overlap.c.tick(); overlap.advance(2099);
  assert(overlap.c.fault() == None && overlap.hw.high);
  overlap.advance(1); assert(overlap.c.fault() == LeakFault && !overlap.hw.high);
  // If both thresholds land on one tick, keep leak priority.
  Rig both;
  both.hw.input.leak2 = true; both.c.tick(); both.advance(2000);
  both.hw.input.motorFault = true; both.c.tick(); both.advance(1000);
  assert(both.c.fault() == LeakFault);
}

static void testPendingFaultGuards() {
  Fake boot; boot.input.motorFault = true;
  Controller c(boot); c.begin();
  boot.now = 900; c.tick(); assert(!boot.high && c.fault() == None);
  boot.input = {}; c.tick();
  boot.now = 1399; c.tick(); assert(!boot.high);
  boot.now = 1400; c.tick(); assert(boot.high);
  boot.now = 19500; boot.input.leak2 = true; c.tick();
  boot.now = 19999; c.tick(); assert(boot.high);
  boot.now = 20000; c.tick(false); assert(!boot.high);
  boot.input = {}; c.tick(); boot.now += 1000; c.tick();
  assert(!boot.high && boot.relays == 2 && c.fault() == None);

  Rig idle; idle.hw.input.leak2 = true;
  assert(idle.c.execute(trigger()) == NotReady && idle.c.execute(cmd(Clear)) == NotReady);
  assert(idle.c.fault() == None && !idle.hw.saves);
  idle.hw.input = {}; idle.c.tick(); idle.advance(499);
  assert(idle.c.execute(trigger()) == NotReady);
  idle.advance(1); assert(idle.c.execute(trigger()) == None);
  idle.advance(149); idle.hw.input.motorFault = true; idle.advance(1);
  assert(!idle.hw.starts && idle.c.fault() == None);
  idle.hw.input = {}; idle.c.tick(); idle.advance(499);
  assert(!idle.hw.starts); idle.advance(1); assert(idle.hw.active == 16);
  idle.hw.input.leak1 = true; idle.advance(1);
  assert(idle.c.execute(cmd(Abort)) == Aborted && !idle.hw.active);

  // A pending physical fault must never postpone an independent scale stop.
  Rig scale; startDispense(scale);
  scale.hw.input.leak1 = true; scale.hw.readOk = false;
  scale.advance(50);
  assert(scale.c.fault() == ScaleFault && !scale.hw.active);
  Rig timeout; auto run = dispense(); run.timeoutX10 = 40;
  assert(timeout.c.execute(run) == None); timeout.advance(3250);
  timeout.hw.input.motorFault = true; timeout.advance(750);
  assert(timeout.c.fault() == Timeout && !timeout.hw.active);
  Rig dose; startDispense(dose); dose.hw.input.leak2 = true;
  dose.hw.sample.weightX10 = 1000; dose.advance(50);
  assert(!dose.hw.active && dose.c.phase() == Phase::Finishing);
  dose.advance(500); assert(!dose.c.busy() && dose.c.fault() == None);
  dose.advance(2451); assert(dose.c.fault() == LeakFault);
}
static void testScaleAndTare() {
  Rig failedArm; failedArm.hw.armOk = false;
  assert(failedArm.c.execute(dispense()) == ScaleFault); assert(!failedArm.hw.starts);
  Rig sauce; assert(sauce.c.execute(dispense(35)) == None);
  assert(sauce.hw.armedScale == 2 && sauce.hw.armedTarget == 1000);
  sauce.advance(2999); assert(!sauce.hw.starts && sauce.hw.reads == 59);
  sauce.hw.sample.weightX10 = 123; sauce.advance(1000); assert(!sauce.hw.starts);
  sauce.advance(1001); assert(sauce.c.fault() == ScaleFault && !sauce.hw.starts);
  for (uint32_t after : {3000u, 3100u, 3200u, 3250u, 3300u}) {
    Rig r; assert(r.c.execute(dispense()) == None); r.advance(after);
    const unsigned starts = r.hw.starts;
    r.hw.readOk = false; r.advance(100);
    assert(r.c.fault() == ScaleFault && !r.hw.active);
    r.advance(5000); assert(r.hw.starts == starts);
  }
  Rig bad; startDispense(bad); bad.hw.sample.weightX10 = 10000; bad.advance(50);
  assert(bad.c.fault() == ScaleFault && !bad.hw.active);
  Rig inRead; assert(inRead.c.execute(dispense()) == None); inRead.advance(3200);
  inRead.hw.faultDuringRead = true; inRead.advance(50);
  assert(inRead.c.fault() == None && !inRead.hw.starts);
  inRead.advance(1000);
  assert(inRead.c.fault() == MotorFault && !inRead.hw.starts);
  Rig late; assert(late.c.execute(dispense()) == None); late.advance(3200);
  late.hw.readDelay = 10000; late.advance(50);
  assert(late.c.fault() == Timeout && !late.hw.starts);
}
static void beginSlowdown(Rig& r) {
  startDispense(r);
  r.hw.sample.weightX10 = 500; r.advance(50);
  assert(!r.hw.active && r.c.phase() == Phase::DeadTime && r.hw.high);
}
static void testDispenseAndNoRestart() {
  Rig r; beginSlowdown(r);
  const unsigned reads = r.hw.reads;
  r.advance(499);
  assert(r.c.busy() && r.hw.high && !r.hw.active && r.hw.relays == 3);
  assert(r.hw.reads == reads + 9 && r.hw.starts == 1);
  r.advance(1);
  assert(r.c.phase() == Phase::RelaySettle && !r.hw.high && !r.hw.active);
  assert(r.hw.relayAt - r.hw.offAt == 500);
  r.advance(49); assert(!r.hw.active);
  r.advance(1); assert(r.hw.active == 16 && !r.hw.high && r.hw.starts == 2);
  r.advance(100); assert(r.hw.active == 16 && r.hw.relays == 4);
  r.hw.sample.weightX10 = 1000; r.advance(50);
  assert(!r.hw.active && r.c.phase() == Phase::Finishing);
  r.advance(500); assert(!r.c.busy() && r.c.fault() == None);
  const unsigned starts = r.hw.starts; r.advance(20000); assert(r.hw.starts == starts);
  Rig timeout; startDispense(timeout); timeout.advance(6750);
  assert(timeout.c.extraLow() && !timeout.hw.active && timeout.hw.high && !timeout.hw.sounding);
  timeout.advance(499); assert(timeout.hw.high && !timeout.hw.active);
  timeout.advance(50); assert(!timeout.hw.high && !timeout.hw.active);
  timeout.advance(1); assert(timeout.hw.active == 16 && timeout.hw.starts == 2);
  timeout.advance(2999); assert(timeout.hw.active == 16 && !timeout.hw.high);
  timeout.advance(1);
  assert(timeout.c.fault() == Timeout && !timeout.hw.active);
  assert(timeout.hw.cancels == 1 && timeout.hw.saves == 1 && !timeout.c.extraLow());
  timeout.advance(10000); assert(timeout.hw.starts == 2);
  Rig early; auto c = dispense(); c.softPctX10 = 0;
  assert(early.c.execute(c) == None); early.advance(3250);
  early.hw.sample.weightX10 = 997; early.advance(50);
  assert(early.c.phase() == Phase::Finishing && !early.hw.active);
  early.advance(1000); assert(!early.c.busy() && early.hw.starts == 1);
  Rig hit; startDispense(hit); hit.hw.sample.flags |= scale_v2::Hit; hit.advance(50);
  assert(!hit.hw.active && hit.c.phase() == Phase::Finishing);
  Rig low; c = dispense(); c.slowPctX10 = 0;
  assert(low.c.execute(c) == None); low.advance(3250); assert(low.hw.active && !low.hw.high);
  low.advance(600); assert(low.hw.active && low.hw.starts == 1 && low.hw.relays == 2);
}
static void testSlowdownStops() {
  // A target or scale hit at either boundary cancels the pending LOW run.
  for (uint32_t after : {50u, 500u, 550u}) {
    Rig r; beginSlowdown(r);
    r.advance(after - 1);
    if (after == 550) r.hw.sample.flags |= scale_v2::Hit;
    else r.hw.sample.weightX10 = 1000;
    r.advance(1);
    assert(r.c.phase() == Phase::Finishing && !r.hw.active);
    assert(r.hw.relays == (after == 550 ? 4u : 3u));
    r.advance(1000); assert(!r.c.busy() && r.hw.starts == 1);
  }
  for (uint32_t after : {250u, 500u, 550u}) {
    Rig r; beginSlowdown(r);
    r.advance(after - 1);
    ++r.hw.now;  // Abort takes priority even on the exact relay/start tick.
    assert(r.c.execute(cmd(Abort)) == Aborted);
    assert(r.c.execute(cmd(Status)) == Aborted && r.c.phase() == Phase::Fault);
    assert(r.hw.relays == (after == 550 ? 4u : 3u));
    r.advance(1000);
    assert(r.c.execute(dispense()) == Aborted && r.hw.starts == 1 && !r.hw.active);
    assert(r.c.execute(cmd(Clear)) == None);
    r.advance(1000); assert(!r.hw.active && r.hw.starts == 1);
  }
  for (Error fault : {LeakFault, MotorFault, ScaleFault}) {
    Rig r; beginSlowdown(r); r.advance(499);
    r.hw.input = {fault == MotorFault, fault == LeakFault, false};
    r.hw.readOk = fault != ScaleFault;
    r.c.tick();
    r.advance(fault == LeakFault ? 3000 : 1000);
    assert(r.c.fault() == fault && r.hw.starts == 1 && !r.hw.high && r.hw.relays == 4);
    assert(r.c.execute(cmd(Abort)) == fault);
  }
  Rig timeout; startDispense(timeout);
  timeout.advance(6450);  // 9700 ms since acceptance, 300 ms to timeout.
  timeout.hw.sample.weightX10 = 500; timeout.advance(50);
  assert(timeout.c.phase() == Phase::DeadTime);
  timeout.advance(250);
  assert(timeout.c.extraLow() && timeout.hw.starts == 1 && timeout.hw.relays == 3);
  timeout.advance(299); assert(!timeout.hw.active);
  timeout.advance(1); assert(timeout.hw.active == 16 && !timeout.hw.high);
  timeout.advance(3000); assert(timeout.c.fault() == Timeout && !timeout.hw.active);
}
static void testDispenseTimeoutLow() {
  // An already LOW motor must not get an extra OFF/ON edge. Cross millis()
  // rollover during the extension. A status-only tick cannot prolong it.
  for (bool alreadySlow : {false, true}) {
    Rig r(true, UINT32_MAX - 12000);
    if (alreadySlow) beginSlowdown(r);
    else {
      auto op = dispense(); op.slowPctX10 = 0;
      assert(r.c.execute(op) == None); r.advance(3300);
    }
    r.advance(6699);
    const auto starts = r.hw.starts, relays = r.hw.relays;
    assert(r.hw.active == 16 && !r.hw.high && !r.c.extraLow());
    r.advance(1, false);
    assert(r.hw.active == 16 && r.c.extraLow() && r.c.execute(cmd(Status)) == None);
    assert(r.c.execute(cmd(Clear)) == Busy && r.c.execute(dispense()) == Busy);
    r.advance(2999); assert(r.hw.active == 16 && !r.hw.high);
    r.advance(1, false); assert(!r.hw.active && r.c.fault() == Timeout);
    assert(r.hw.starts == starts && r.hw.relays == relays && r.hw.saves == 1);
    assert(r.c.execute(dispense()) == Timeout);
    assert(r.c.execute(cmd(Clear)) == None && r.c.phase() == Phase::Idle);
    r.hw.sample.weightX10 = 0;
    startDispense(r); r.advance(6750);  // A new command gets its own extension.
    assert(r.c.extraLow() && r.hw.saves == 2);
  }
  // Cutoff can straddle the nominal deadline, the relay transition or the
  // last sample of LOW. Settling never starts a pump or causes a false timeout.
  for (uint32_t hitAt : {9950u, 10000u, 10500u, 10550u, 10600u, 13500u}) {
    Rig r; startDispense(r); r.advance(hitAt - 3251);
    const unsigned starts = r.hw.starts;
    if (hitAt == 10550) r.hw.sample.flags |= scale_v2::Hit;
    else r.hw.sample.weightX10 = 1000;
    r.advance(1);
    assert(r.c.phase() == Phase::Finishing && !r.hw.active && !r.c.extraLow());
    r.advance(500); assert(r.c.phase() == Phase::Idle && r.c.fault() == None);
    r.advance(6000); assert(r.hw.starts == starts && r.hw.cancels == 1);
  }
  // A late fresh sample delays the LOW enable. Its three seconds begin
  // on that enable, not on the first scheduled relay-settling tick.
  Rig delayed; startDispense(delayed); delayed.advance(7250);
  delayed.hw.frozen = true; delayed.advance(149); assert(!delayed.hw.active);
  delayed.hw.frozen = false; delayed.advance(1); assert(delayed.hw.active == 16);
  delayed.advance(2999); assert(delayed.hw.active == 16 && !delayed.hw.high);
  delayed.advance(1); assert(!delayed.hw.active && delayed.c.fault() == Timeout);

  // The largest timeout still gets exactly one extension, even across wrap.
  Rig longest(true, UINT32_MAX - 600800);
  auto op = dispense(); op.timeoutX10 = 6000;
  assert(longest.c.execute(op) == None);
  longest.advance(600000); assert(longest.c.extraLow() && !longest.hw.active);
  longest.advance(3549); assert(longest.hw.active == 16 && !longest.hw.high);
  longest.advance(1); assert(!longest.hw.active && longest.c.fault() == Timeout);
  uint16_t regs[11];
  longest.c.result(Timeout, 0, regs);
  assert(regs[5] == 6035 && longest.hw.saves == 1 && longest.hw.starts == 2);
}
static void testDispenseTimeoutStops() {
  for (uint32_t at : {10000u, 10500u, 10550u, 11500u, 13550u}) {
    Rig r; startDispense(r); r.advance(at - 3251);
    const unsigned starts = r.hw.starts;
    ++r.hw.now;
    assert(r.c.execute(cmd(Abort)) == Aborted && !r.hw.active);
    r.advance(5000); assert(r.hw.starts == starts && r.c.fault() == Aborted);
  }
  for (uint32_t after : {0u, 600u}) {
    for (auto fault : {ScaleFault, OverLoad, MotorFault, LeakFault, LinkFault}) {
      Rig r; startDispense(r); r.advance(6750 + after);
      const auto starts = r.hw.starts;
      if (fault == ScaleFault) r.hw.frozen = true;
      if (fault == OverLoad) r.hw.sample.flags |= scale_v2::Over | scale_v2::Hit;
      if (fault == MotorFault) r.hw.input.motorFault = true;
      if (fault == LeakFault) r.hw.input.leak2 = true;
      if (fault == LinkFault) r.c.linkFault();
      r.c.tick(); r.advance(5000);
      // A blocked LOW restart has a 1 s deadline. A leak has a 3 s debounce.
      const auto expected = fault == LeakFault ? Timeout : fault;
      assert(!r.hw.active && r.c.fault() == expected && r.hw.starts == starts);
    }
  }
  Rig blocked; startDispense(blocked); blocked.advance(6750);
  blocked.hw.input.motorFault = true; blocked.advance(600);
  blocked.hw.input.motorFault = false; blocked.advance(400);
  assert(blocked.c.fault() == Timeout && !blocked.hw.active && blocked.hw.starts == 1);
  Rig stale; startDispense(stale); stale.advance(6500); stale.advance(250, false);
  assert(stale.c.fault() == ScaleFault && !stale.hw.active && stale.hw.starts == 1);
  Rig crossing; startDispense(crossing); crossing.advance(6699);
  crossing.hw.readDelay = 50; crossing.hw.readOk = false; crossing.advance(1);
  assert(crossing.c.fault() == ScaleFault && !crossing.hw.active);
  Rig initial; auto op = dispense(); op.timeoutX10 = 32;
  assert(initial.c.execute(op) == None); initial.advance(6000);
  assert(initial.c.fault() == Timeout && !initial.hw.starts);
}
static void testStarvationAndWrap() {
  Rig flood; startDispense(flood); flood.advance(250, false);
  assert(flood.c.fault() == ScaleFault && !flood.hw.active);
  Rig tareFlood; assert(tareFlood.c.execute(dispense()) == None); tareFlood.advance(5000, false);
  assert(tareFlood.c.fault() == ScaleFault && !tareFlood.hw.starts);
  Rig tx; assert(tx.c.execute(trigger(11, 1)) == None); tx.advance(150);
  tx.advance(100, false); assert(!tx.hw.active && !tx.c.busy());
  Rig wrap(true, UINT32_MAX - 700);
  assert(wrap.c.execute(trigger(11, 10, true)) == None); wrap.advance(1150);
  assert(!wrap.hw.active && !wrap.c.busy() && wrap.hw.starts == 1);
  Rig wrapDispense(true, UINT32_MAX - 1000); startDispense(wrapDispense);
  wrapDispense.advance(6750); assert(wrapDispense.c.extraLow());
  wrapDispense.advance(3550); assert(wrapDispense.c.fault() == Timeout);
  Rig wrapRest(true, UINT32_MAX - 4000); beginSlowdown(wrapRest);
  wrapRest.advance(499); assert(wrapRest.hw.high && !wrapRest.hw.active);
  wrapRest.advance(51); assert(!wrapRest.hw.high && wrapRest.hw.active == 16);
}
static std::vector<uint8_t> frame(std::vector<uint16_t> regs,
                                 uint16_t readStart = 0x100, uint16_t readQty = 11,
                                 uint16_t writeStart = 0) {
  std::vector<uint8_t> b = {1, 0x17};
  for (uint16_t word : {readStart, readQty, writeStart, static_cast<uint16_t>(regs.size())}) {
    b.push_back(word >> 8); b.push_back(word & 255);
  }
  b.push_back(regs.size() * 2);
  for (uint16_t word : regs) { b.push_back(word >> 8); b.push_back(word & 255); }
  const uint16_t crc = crc16(b.data(), b.size()); b.push_back(crc & 255); b.push_back(crc >> 8);
  return b;
}
static void fixCrc(std::vector<uint8_t>& b) {
  const uint16_t crc = crc16(b.data(), b.size() - 2);
  b[b.size() - 2] = crc & 255; b.back() = crc >> 8;
}
static size_t transact(Rig& r, const std::vector<uint8_t>& b, uint8_t* out, size_t capacity = 27) {
  return processModbus(b.data(), b.size(), out, capacity, r.c);
}
static void testModbus() {
  const uint8_t known[] = {1,3,0,0,0,10}; assert(crc16(known, sizeof(known)) == 0xCDC5);
  uint8_t out[27]; Rig r;
  auto f = frame({12, 1, 35, 10, 1});
  assert(transact(r, f, out) == 27 && out[2] == 22 && out[4] == 0 && out[10] == 1);
  assert(out[16] == 2 && out[20] == 15);  // Sauce15, scale 2, channel 15.
  assert(out[24] == 1);  // Commissioned status in test fixture.
  r.advance(150); assert(r.hw.active == 15);
  assert(transact(r, frame({12, 0, 11, 10, 0}), out) == 27 && out[6] == Busy);
  assert(r.hw.active == 15);
  assert(transact(r, frame({3, 0}), out) == 27 && !r.hw.active && r.c.fault() == Aborted);
  assert(out[4] == 1 && out[6] == Aborted && out[8] == 6 && out[18] == 6);
  assert(transact(r, frame({1, 0}), out) == 27 && out[6] == Aborted);
  assert(transact(r, frame({2, 0}), out) == 27 && out[4] == 0 && out[8] == 0);
  Rig locked(false); assert(transact(locked, f, out) == 27 && out[6] == HardwareLocked);
  for (const auto& bad : {
      frame({12,0,11,10,0}, 0x100, 0), frame({12,0,11,10,0}, 0x100, 14),
      frame({12,0,11,10,0}, 0x10C, 2), frame({12,0,11,10,0}, 0xFFFF, 2),
      frame({12,0,11,10,0}, 0x100, 11, 1), frame({12,0,11,10,0}, 0x100, 11, 0xFFFF),
      frame({12,0}), frame({12,0,11,10}), frame({1,0,11}), frame({12})}) {
    Rig x; assert(transact(x, bad, out) == 5 && out[1] == 0x97);
    assert(!x.c.busy() && !x.hw.starts && x.hw.high && x.hw.relays == 1);
  }
  Rig x;
  assert(transact(x, f, out, 26) == 0 && !x.c.busy());
  auto wrapped = f; wrapped[8] = 1; wrapped[9] = 5; fixCrc(wrapped);
  assert(transact(x, wrapped, out) == 5 && !x.c.busy());
  auto corrupt = f; corrupt[15] ^= 1; assert(transact(x, corrupt, out) == 0);
  for (uint8_t address : {0,2,255}) {
    auto other = f; other[0] = address; fixCrc(other); assert(transact(x, other, out) == 0);
  }
  assert(transact(x, frame({12,0,18,10,0}), out) == 27 && out[6] == BadArgs && !x.c.busy());
  assert(transact(x, frame({99,0}), out) == 27 && out[6] == InvalidCommand);
  assert(transact(x, frame({1,0}, 0x109, 2), out) == 9);
  assert(out[3] == 3 && out[4] == 0 && out[6] == 1);  // Firmware 0x0300, enabled.
  // Modbus timeouts are still in seconds. Reject large words before conversion.
  for (uint16_t seconds : {0, 601, 6555, 65535}) {
    Rig bad;
    assert(transact(bad, frame({Dispense,1,24,1000,900,980,seconds}), out) == 27);
    assert(out[6] == BadArgs && !bad.hw.saves && !bad.hw.armedScale);
  }
  Rig dose;
  assert(transact(dose, frame({Dispense,1,24,1000,900,980,4}), out) == 27 && out[6] == None);
  dose.advance(3999); assert(dose.hw.active == 4);
  dose.advance(1); assert(dose.c.extraLow() && !dose.hw.active);
  uint8_t result[31];
  auto status = frame({Status,0}, 0x100, 13);
  assert(transact(dose, status, result, 31) == 31 && !result[6] && result[8] == 1 &&
         result[18] == 2 && result[26] == 2 && result[28] == 1);
  dose.advance(550); assert(dose.hw.active == 4 && !dose.hw.high);
  assert(transact(dose, status, result, 31) == 31 && result[18] == 4 && result[28] == 1);
  dose.advance(3000); assert(dose.c.fault() == Timeout && !dose.hw.active);
  assert(transact(dose, status, result, 31) == 31 && result[6] == Timeout &&
         result[8] == 5 && result[18] == 6 && result[28] == 1 && dose.hw.saves == 1);
}
static void testReceiveAndCli() {
  RtuReceiver rx;
  for (unsigned i = 0; i < 300; ++i) rx.feed(i, i * 500);
  assert(rx.length() == 0 && !rx.ready(149500 + 2099) && rx.ready(149500 + 2100));
  rx.reset(); for (uint8_t byte : frame({1,0})) rx.feed(byte, UINT32_MAX - 100);
  assert(rx.length() == 17 && rx.ready(2000));
  Command c;
  for (const char* s : {"trigger Milk1 1", "trigger m7 1.5 speed", "trigger Sauce15 2 s",
                        "trigger s1 1", "trigger 45 1", "dispense Milk2 10.5 50 20 30",
                        "STATUS", "clear", "abort", "rinse 1.0"}) assert(parseCli(s, c));
  assert(parseCli("trigger 25 1", c) && c.motorId == 32);
  for (const char* s : {"dispense sauce4 100 90 98 20", "dispense sauce4 100.0 90.0 98.0 20.0"}) {
    assert(parseCli(s, c) && c.motorId == 24);
    assert(c.targetX10 == 1000 && c.slowPctX10 == 900 && c.softPctX10 == 980 && c.timeoutX10 == 200);
  }
  for (const char* s : {"trigger s4 20", "trigger s4 20.0", "rinse 20", "rinse 20.0"})
    assert(parseCli(s, c) && c.durationX10 == 200);
  assert(parseCli("dispense s4 100.5 90.1 98.9 20.5", c) && c.targetX10 == 1005 &&
         c.slowPctX10 == 901 && c.softPctX10 == 989 && c.timeoutX10 == 205);
  for (const char* s : {"trigger Sauce16 1", "trigger Milk8 1", "trigger 47 1", "trigger m1 -1", "trigger m1 nan",
                        "trigger m1 1junk", "trigger m1 1.01", "trigger m1 1 xyz", "status extra",
                        "rinse 99999999999999999999999", "rinse +1", "rinse 1e2", "rinse 1.",
                        "dispense m1 10 50 50 1.55", "dispense m1 10 50 50 20.",
                        "dispense s4.0 100 90 98 20", "trigger m1 1 s extra", ""}) assert(!parseCli(s, c));
  LineReceiver line;
  for (char b : std::vector<char>(200, 'x')) assert(!line.feed(b));
  assert(line.feed('\n') && line.invalid()); line.reset();
  for (char b : {'s','t','a','t','u','s'}) assert(!line.feed(b));
  assert(line.feed('\r') && !line.invalid() && parseCli(line.line(), c)); line.reset();
  assert(!line.feed('\n')); assert(!line.feed('\0')); assert(line.feed('\n') && line.invalid());
}
static void testFuzz() {
  std::mt19937 random(0xC0FFEE);
  uint8_t out[27]; Rig r(false);
  for (unsigned i = 0; i < 50000; ++i) {
    std::vector<uint8_t> b(random() % 300);
    for (auto& byte : b) byte = random();
    if (b.size() >= 4 && (i % 2)) { b[0] = 1; b[1] = 0x17; fixCrc(b); }
    processModbus(b.data(), b.size(), out, sizeof(out), r.c);
    assert(!r.hw.starts && !r.hw.relays && !r.hw.active);
  }
  // Valid CRC + otherwise valid motor command + corrupt structural field:
  // proves rejection before actuation, even with commissioning enabled.
  for (unsigned i = 0; i < 10000; ++i) {
    Rig enabled;
    auto b = frame({12, 0, 11, 10, 0});
    const size_t field = 2 + random() % 9;
    b[field] ^= uint8_t(1 + random() % 255); fixCrc(b);
    // The extended result block permits offsets 1 and 2 and smaller counts.
    if (field == 3) { b[field] = 13; fixCrc(b); }
    if (field == 5) { b[field] = 0; fixCrc(b); }
    processModbus(b.data(), b.size(), out, sizeof(out), enabled.c);
    assert(!enabled.c.busy() && !enabled.hw.starts && enabled.hw.high && enabled.hw.relays == 1);
  }
}
static void feedUsb(UsbConsole& usb, const char* text) {
  while (*text) {
    assert(usb.canReceive());
    usb.feed(*text++);
  }
  usb.service();
}
static std::string drainUsb(UsbConsole& usb) {
  std::string text;
  while (usb.hasOutput()) { text += usb.outputByte(); usb.consumeOutput(); }
  return text;
}
// Check every millisecond through the last falling edge. tick(false)
// exercises the path used during RS-485 transmission.
static void expectBeeps(Rig& r, unsigned count, unsigned width) {
  const unsigned before = r.hw.pulses;
  const unsigned end = count * (width + 150) - 150;
  for (unsigned t = 0; t < end; ++t) {
    assert(r.hw.sounding == (t % (width + 150) < width));
    r.advance(1, false);
  }
  assert(!r.hw.sounding && r.hw.pulses == before + count - 1);
}
static void testBuzzerStartupAndUsb() {
  for (uint32_t boot : {0u, UINT32_MAX - 525u, UINT32_MAX - 20100u}) {
    Rig r(true, boot);
    assert(r.hw.high && r.hw.pulses == 1);
    expectBeeps(r, 2, 50);
    UsbConsole usb(r.c); usb.begin();
    assert(drainUsb(usb).find("abort | beep\r\n") != std::string::npos);
    for (auto line : {"help\n", "list\n", "status\n", "beep 3\n", "beepx\n"}) {
      feedUsb(usb, line); drainUsb(usb);
      assert(!r.hw.sounding && r.hw.pulses == 2);
    }
    uint8_t out[27];
    assert(transact(r, frame({Status, 0}), out) == 27 && r.hw.pulses == 2);
    feedUsb(usb, "  BeEp \t\r");
    feedUsb(usb, "\n");
    assert(drainUsb(usb) == "Buzzer test | 1 short beep\r\n");
    feedUsb(usb, "beep\n");
    assert(drainUsb(usb) == "beep rejected | Busy\r\n");
    expectBeeps(r, 1, 50);
    feedUsb(usb, "@beep\n");
    assert(drainUsb(usb).find("kind=reply cmd=beep ack=ok usb=2 rc=0") == 0);
    expectBeeps(r, 1, 50);
    assert(!r.hw.active && !r.hw.starts && !r.hw.armedScale && !r.hw.saves && r.hw.high);
    r.advance(19999 - (r.hw.now - boot));
    assert(r.hw.pulses == 4 && !r.hw.sounding && r.hw.high);
    r.advance(1, false); assert(!r.hw.high);
    expectBeeps(r, 1, 300);
    // Expired one-shots never wake up at half or full millis() rollover.
    for (uint32_t delta : {0x80000000u, 0x80000000u, 10001u}) {
      r.hw.now += delta; r.c.tick();
      assert(!r.hw.sounding && r.hw.pulses == 5 && !r.hw.high);
    }
  }
  Rig locked(false); locked.advance(20500); assert(!locked.hw.pulses);
}
static void testBuzzerRunsAndStops() {
  for (auto op : {trigger(), rinse(), dispense()}) {
    Rig r;
    assert(r.hw.sounding && r.c.execute(op) == None && !r.hw.sounding);
    UsbConsole usb(r.c); usb.begin(); drainUsb(usb);
    feedUsb(usb, "beep\n");
    assert(drainUsb(usb) == "beep rejected | Busy\r\n");
    if (op.opcode == Dispense) {
      r.advance(3250); r.hw.sample.weightX10 = 500; r.advance(600);
      assert(r.hw.active && !r.hw.high && !r.hw.sounding);
      r.hw.sample.weightX10 = 1000; r.advance(549);
    } else {
      r.advance(1149);
    }
    assert(r.c.busy() && !r.hw.sounding && r.hw.pulses == 1);
    r.advance(1); assert(!r.c.busy() && !r.hw.active && r.c.fault() == None);
    expectBeeps(r, 1, 50);
    r.advance(21000); assert(r.hw.pulses == 2);  // No startup expiry after handoff.
  }
  for (Error reason : {Aborted, ScaleFault, Timeout}) {
    Rig r;
    auto op = dispense(); op.timeoutX10 = 10;
    assert(r.c.execute(op) == None);
    if (reason == Aborted) {
      uint8_t out[27];
      assert(transact(r, frame({Abort, 5}), out) == 27 && out[6] == Aborted);
    } else if (reason == ScaleFault) {
      r.hw.readOk = false; r.advance(50);
    } else r.advance(1000);
    assert(r.c.fault() == reason && !r.hw.active);
    assert(r.c.testBeep() == reason && r.c.execute(cmd(Status)) == reason);
    if (reason == Aborted) expectBeeps(r, 2, 300);
    else expectBeeps(r, reason == ScaleFault ? 3 : 4, 50);
    const unsigned pulses = r.hw.pulses;
    assert(r.c.execute(cmd(Abort)) == reason);
    r.advance(21000); assert(!r.hw.sounding && r.hw.pulses == pulses);
    assert(r.c.execute(cmd(Clear)) == None);
    expectBeeps(r, 2, 50);
    assert(r.c.execute(cmd(Clear)) == None && !r.hw.sounding);
  }
}
static void testBuzzerOneShotAlarms() {
  Fake wet; wet.input.leak1 = true;
  Controller bootFault(wet); bootFault.begin();
  wet.now = 2999; bootFault.tick();
  assert(!wet.sounding && !wet.high && bootFault.fault() == None);
  wet.now = 3000; bootFault.tick();
  assert(wet.sounding && !wet.high && bootFault.fault() == LeakFault);
  wet.input.leak1 = false; bootFault.tick();
  wet.now += 300; bootFault.tick(); assert(!wet.sounding);
  wet.now += 200; bootFault.tick();
  assert(wet.sounding && !wet.high && !wet.starts);
  // Clearing mid-pulse stops the alarm, then plays the two clear chirps.
  assert(bootFault.execute(cmd(Clear)) == None && !wet.sounding);
  wet.now += 150; bootFault.tick(); assert(wet.sounding);
  wet.now += 50; bootFault.tick(); assert(!wet.sounding);
  wet.now += 150; bootFault.tick(); assert(wet.sounding);
  wet.now += 50; bootFault.tick(); assert(!wet.sounding);
  wet.now += 10000; bootFault.tick(); assert(!wet.sounding && !wet.high);
  for (bool leak : {false, true}) {
    Rig r(true, UINT32_MAX - 1600);
    auto run = rinse(); run.durationX10 = 50;
    assert(r.c.execute(run) == None);
    r.advance(200); assert(r.hw.active == 23);
    r.hw.input = {!leak, leak, false};
    r.c.tick(false);
    r.advance(leak ? 2999 : 999, false);
    assert(r.hw.active == 23 && !r.hw.sounding && r.c.fault() == None);
    r.advance(1, false);
    const Error error = leak ? LeakFault : MotorFault;
    assert(!r.hw.active && r.c.fault() == error);
    const unsigned count = leak ? 3 : 5, width = leak ? 300 : 50;
    expectBeeps(r, count, width);
    const unsigned announced = r.hw.pulses;
    for (int i = 0; i < 3; ++i) {
      assert(r.c.execute(cmd(Clear)) == error && r.c.testBeep() == error);
      assert(r.c.execute(cmd(Status)) == error && r.c.execute(cmd(Abort)) == error);
      r.advance(10000, i != 1);
      assert(!r.hw.sounding && r.hw.pulses == announced && !r.hw.active);
    }
    // A confirmed input can drop and return before clear. Both leak probes
    // use one code. Their individual changes are still logged.
    r.hw.input = {}; r.advance(600);
    r.hw.input = {!leak, false, leak}; r.advance(3500);
    assert(r.c.fault() == error && !r.hw.sounding && r.hw.pulses == announced);
    r.hw.input = {}; r.c.tick();
    assert(r.c.execute(cmd(Clear)) == NotReady);
    r.advance(500);
    assert(r.c.execute(cmd(Clear)) == None);
    expectBeeps(r, 2, 50);
    const unsigned pulses = r.hw.pulses;
    r.advance(21000); assert(!r.hw.sounding && r.hw.pulses == pulses);
    // A new incident after a successful clear must sound again.
    r.hw.input = {!leak, leak, false}; r.c.tick();
    r.advance(leak ? 3000 : 1000);
    assert(r.c.fault() == error);
    expectBeeps(r, count, width);
    assert(r.hw.pulses == pulses + count);
  }
  // Confirm a leak during a test beep. The alarm follows a quiet gap.
  Rig r; r.hw.input.leak1 = true; r.c.tick();
  r.advance(2990); assert(r.c.testBeep() == None && r.hw.sounding);
  r.advance(10); assert(!r.hw.sounding && !r.hw.high);
  r.advance(149); assert(!r.hw.sounding); r.advance(1);
  expectBeeps(r, 3, 300);
  // Physical alarms can still be heard after a prior software stop.
  Rig stopped; stopped.advance(250); stopped.c.execute(cmd(Abort));
  expectBeeps(stopped, 2, 300);
  stopped.hw.input.motorFault = true; stopped.c.tick(); stopped.advance(1000);
  expectBeeps(stopped, 5, 50);
  stopped.hw.input.leak1 = true; stopped.c.tick(); stopped.advance(3000);
  expectBeeps(stopped, 3, 300);
  const unsigned announced = stopped.hw.pulses;
  stopped.hw.input.leak1 = false; stopped.advance(20000);
  assert(!stopped.hw.sounding && stopped.hw.pulses == announced);
  assert(stopped.c.fault() == Aborted);
}
static void testManualStartupWindow() {
  for (uint32_t boot : {0u, UINT32_MAX - 1000u}) {
    Fake hw; hw.now = hw.offAt = boot;
    Controller c(hw); c.begin();
    UsbConsole usb(c); usb.begin();  // Boot guide itself is not a command.
    hw.now = boot + 499; c.tick(); assert(!hw.high && !hw.relays);
    ++hw.now; c.tick(); assert(hw.high && hw.relays == 1);
    hw.now = boot + 19999; c.tick();
    assert(hw.high && !c.busy() && !hw.starts && !hw.armedScale);
    ++hw.now; c.tick(false);  // A full USB output buffer or RTU traffic cannot extend it.
    assert(!hw.high && hw.relays == 2 && !hw.starts);
    hw.now = boot + 500; c.tick();  // Same timestamp after another full millis() cycle.
    assert(!hw.high && hw.relays == 2 && !hw.starts);
  }
  for (uint32_t t : {0u, 499u, 500u, 19999u, 20000u}) {
    Fake hw; Controller c(hw); c.begin();
    hw.now = t;
    assert(c.execute(cmd(Status)) == None);
    hw.now = 20001; c.tick();
    assert(!hw.relays && !hw.starts);  // Never pulse HIGH on command processing.
  }
  for (bool leak : {true, false}) {
    for (bool atBoot : {true, false}) {
      Fake hw; Controller c(hw);
      if (atBoot) hw.input = {!leak, leak, false};
      c.begin(); hw.now = 500; c.tick(); assert(hw.high == !atBoot);
      hw.input = {!leak, leak, false}; c.tick(false);
      hw.now = (atBoot ? 0 : 500) + (leak ? 2999 : 999);
      c.tick(); assert(hw.high == !atBoot && c.fault() == None);
      ++hw.now; c.tick(false);
      assert(!hw.high && !hw.starts && c.fault() == (leak ? LeakFault : MotorFault));
      hw.input = {}; c.tick(); hw.now += 500;
      assert(c.execute(cmd(Clear)) == None);
      hw.now += 1000; c.tick(); assert(!hw.high && !hw.starts);
    }
  }
  Rig locked(false); locked.advance(20000);
  assert(!locked.hw.relays && !locked.hw.starts);
  Fake early; Controller c(early); c.begin();
  assert(c.execute(rinse()) == NotReady);
  early.now = 1000; c.tick(); assert(early.high && !early.starts);
}
static void testManualCommandHandoff() {
  for (const char* line : {"help\n", "list\n", "status\n", "clear\n", "abort\n"}) {
    Rig r; UsbConsole usb(r.c); usb.begin();
    assert(r.hw.high && usb.hasOutput());
    feedUsb(usb, line);  // The boot reply is still draining.
    const bool stop = !strcmp(line, "clear\n") || !strcmp(line, "abort\n");
    assert(r.hw.high == !stop && r.hw.relays == (stop ? 2u : 1u) && !r.hw.starts);
    r.advance(20000); assert(!r.hw.high && r.hw.relays == 2 && !r.hw.starts);
  }
  Rig r; uint8_t out[27];
  auto corrupt = frame({Status, 1}); corrupt.back() ^= 1;
  assert(transact(r, corrupt, out) == 0 && r.hw.high);
  auto foreign = frame({Status, 2}); foreign[0] = 2; fixCrc(foreign);
  assert(transact(r, foreign, out) == 0 && r.hw.high);
  assert(transact(r, frame({Status, 3}), out) == 27 && r.hw.high);
  r.advance(1000); assert(r.hw.high && !r.hw.starts);
  assert(r.c.execute(rinse()) == None);
  r.advance(99); assert(r.hw.high && r.hw.relays == 1 && !r.hw.active);
  r.advance(1); assert(r.hw.high && !r.hw.active);
  r.advance(50); assert(r.hw.active == 23);
  Rig low; assert(low.c.execute(trigger()) == None && !low.hw.high);
  low.advance(149); assert(!low.hw.starts);
  low.advance(1); assert(!low.hw.high && low.hw.active == 16);
  Rig tare; assert(tare.c.execute(dispense()) == None && !tare.hw.high);
  tare.advance(3199); assert(!tare.hw.high && !tare.hw.starts);
}
static void testManualLowAfterRun() {
  for (auto command : {rinse(), trigger(11, 10, true)}) {
    Rig r; r.advance(19000);
    assert(r.hw.high && r.c.execute(command) == None);
    r.advance(150); assert(r.hw.active && r.hw.relays == 1);
    r.advance(350); assert(r.hw.now == 20000 && r.hw.high && r.hw.active);
    r.advance(650); assert(!r.hw.active && !r.c.busy() && r.hw.high);
    r.advance(99, false); assert(r.hw.high);
    r.advance(1, false); assert(!r.hw.high && r.hw.relays == 2);
  }
  for (Error error : {Aborted, LeakFault, MotorFault}) {
    Rig r; auto run = rinse(); run.durationX10 = 50;
    assert(r.c.execute(run) == None);
    r.advance(150); assert(r.hw.active == 23 && r.hw.high);
    if (error == Aborted) assert(r.c.execute(cmd(Abort)) == Aborted);
    else {
      r.hw.input = {error == MotorFault, error == LeakFault, false}; r.c.tick();
      r.advance(error == MotorFault ? 1000 : 3000);
    }
    assert(!r.hw.active && r.hw.high && r.c.fault() == error);
    r.advance(99); assert(r.hw.high);
    r.advance(1); assert(!r.hw.high && r.hw.starts == 1);
  }
  Rig dose; startDispense(dose);
  dose.hw.sample.flags |= scale_v2::Hit; dose.advance(50);
  assert(!dose.hw.active && dose.hw.high);
  dose.advance(600); assert(!dose.c.busy() && !dose.hw.high && dose.hw.starts == 1);
}
static void testTimedStartDeadline() {
  for (const auto& op : {trigger(), trigger(11, 10, true), rinse()}) {
    for (bool settled : {false, true}) {
      Rig r(true, UINT32_MAX - 1200);
      assert(r.c.execute(op) == None);
      if (settled) r.advance(100);
      r.advance(settled ? 899 : 999, false);
      assert(r.c.busy() && !r.hw.starts);
      r.advance(1, false);
      assert(!r.c.busy() && r.c.fault() == Timeout && !r.hw.starts);
      r.advance(100, false); assert(!r.hw.high);
      r.advance(60000); assert(!r.hw.starts && !r.hw.high && r.c.fault() == Timeout);
    }
  }
  Rig status; assert(status.c.execute(rinse()) == None);
  status.advance(100); status.hw.now += 900;
  assert(status.c.execute(cmd(Status)) == Timeout && !status.hw.starts);
  Rig late; assert(late.c.execute(rinse()) == None);
  late.advance(100); late.advance(898, false); late.advance(1);
  assert(late.hw.active == 23 && late.hw.high);
  late.advance(999); assert(late.hw.active == 23);
  late.advance(1); assert(!late.hw.active && late.c.fault() == None);
}
// The production loop calls service even with an empty USB RX buffer.
static std::string notices(UsbConsole& usb) {
  std::string result;
  for (int i = 0; i <= 16; ++i) {
    usb.service();
    if (!usb.hasOutput()) return result;
    const auto line = drainUsb(usb);
    assert(line.size() < 640 && line.substr(line.size() - 2) == "\r\n");
    result += line;
  }
  assert(false);  // No periodic reprint or unbounded queue.
  return result;
}
static void testUsbDispenseEvents() {
  Rig r(true, UINT32_MAX - 4000); UsbConsole usb(r.c); usb.begin(); drainUsb(usb);
  feedUsb(usb, "dispense Sauce4 100 90 98 20\n");
  assert(drainUsb(usb).find("dispense accepted") == 0);
  assert(notices(usb) == "[event] TARING | Sauce scale | motor=Sauce4 | elapsed=0.0 s\r\n");
  r.advance(3100); assert(notices(usb).find("[event] Tare ready") == 0);
  r.hw.sample.weightX10 = 6; r.advance(150);
  assert(notices(usb) == "[event] Checking zero again | motor=Sauce4 | weight=0.6 g | elapsed=3.1 s\r\n");
  r.hw.sample.weightX10 = 0; r.advance(300);
  const auto running = notices(usb);
  assert(running.find("Tare ready") < running.find("Relay settling | speed=HIGH"));
  assert(running.find("Relay settling | speed=HIGH") < running.find("RUNNING | speed=HIGH"));
  assert(r.hw.active == 4);
  r.hw.sample.weightX10 = 230; r.advance(5000);
  assert(notices(usb).empty());  // Changing readings do not stream.
  r.hw.sample.weightX10 = 901; r.advance(600);
  r.hw.sample.weightX10 = 1000; r.advance(50);
  r.hw.sample.weightX10 = 1002; r.advance(500);
  // The queued measurements must describe their own transitions.
  const auto finished = notices(usb);
  const auto slow = finished.find("Motor off | switching to LOW | motor=Sauce4 | weight=90.1 g");
  const auto low = finished.find("RUNNING | speed=LOW | motor=Sauce4 | weight=90.1 g");
  const auto cutoff = finished.find("Cutoff | motor off | settling | motor=Sauce4 | weight=100.0 g");
  const auto done = finished.find("Completed | IDLE | motor=Sauce4 | weight=100.2 g");
  assert(slow < low && low < cutoff && cutoff < done && done != std::string::npos);
  assert(r.hw.saves == 1 && r.hw.starts == 2 && !r.hw.probes[0] && !r.hw.probes[1]);
  r.advance(60000); assert(notices(usb).empty());
  r.hw.sample.weightX10 = 0;
  feedUsb(usb, "dispense Milk1 100 0 50 4\n"); drainUsb(usb);
  r.advance(4000); assert(notices(usb).find("Timeout extension | up to 3 s LOW") != std::string::npos);
  r.advance(3000);
  assert(notices(usb) == "[event] FAULT Timeout | motor=Milk1 | weight=0.0 g | elapsed=7.0 s\r\n");
}
static void testUsbFaultEvents() {
  Rig r; UsbConsole usb(r.c); usb.begin(); drainUsb(usb);
  r.advance(20000); drainUsb(usb); notices(usb);
  r.hw.input.motorFault = true; r.c.tick(); r.advance(999);
  assert(notices(usb).empty());
  r.advance(1, false);
  assert(notices(usb) == "[event] FAULT MotorFault | motor fault input\r\n");
  r.advance(30000); assert(notices(usb).empty());
  r.hw.input.leak2 = true; r.c.tick(); r.advance(3000);
  assert(notices(usb) == "[event] Alarm inputs changed | latched=MotorFault | motor fault input | leak sensor 2\r\n");
  r.advance(30000); assert(notices(usb).empty() && r.c.fault() == MotorFault);
  r.hw.input = {}; r.advance(501);
  assert(notices(usb) == "[event] Alarm inputs inactive | latched=MotorFault\r\n");
  feedUsb(usb, "clear\n"); assert(drainUsb(usb) == "Cleared | IDLE\r\n" && notices(usb).empty());
  for (int i = 0; i < 4; ++i) {
    Rig fail; UsbConsole debug(fail.c); debug.begin(); drainUsb(debug);
    startDispense(fail);
    fail.hw.sample.weightX10 = 123; fail.advance(50); notices(debug);
    if (i == 0) fail.hw.readOk = false;
    if (i == 1) fail.hw.frozen = true;
    if (i == 2) fail.hw.sample.flags = scale_v2::Failure;
    if (i == 3) fail.hw.sample.flags |= scale_v2::Over | scale_v2::Hit;
    fail.advance(1000);
    const auto fault = notices(debug);
    const char* why[] = {"ScaleFault | Milk scale no reply", "ScaleFault | Milk scale stale reading",
                         "ScaleFault | Milk scale sensor fault", "OverLoad | Milk scale"};
    assert(fault.find(std::string("[event] FAULT ") + why[i] + " | motor=Milk1") == 0);
    assert(fault.find(i == 3 ? "weight>999.0 g" : "weight=12.3 g") != std::string::npos);
    assert(!fail.hw.active && notices(debug).empty());
  }
}
static void testUsbEventTraffic() {
  Rig r; UsbConsole usb(r.c); usb.begin(); drainUsb(usb);
  uint8_t out[27];
  assert(transact(r, frame({Trigger,1,11,30,0}), out) == 27);
  r.advance(150);
  assert(notices(usb).find("[event] Modbus trigger accepted | motor=Milk1") == 0);
  for (int i = 0; i < 100; ++i) assert(transact(r, frame({Status,0}), out) == 27);
  assert(notices(usb).empty());
  assert(transact(r, frame({Abort,0}), out) == 27 && !r.hw.active);
  assert(transact(r, frame({Clear,0}), out) == 27);
  assert(notices(usb) == "[event] Modbus abort | FAULT Aborted\r\n[event] Modbus clear | IDLE\r\n");
  feedUsb(usb, "rinse 30\n"); drainUsb(usb);
  r.advance(100); usb.service(); assert(usb.hasOutput());
  r.advance(50); assert(r.hw.active == 23);
  feedUsb(usb, "abort\n"); assert(!r.hw.active && r.c.fault() == Aborted);
  assert(drainUsb(usb).find("[event] Relay settling") == 0);
  usb.service(); assert(drainUsb(usb).find("FAULT Aborted") == 0);
  assert(notices(usb).find("[event] Earlier | RUNNING | speed=HIGH | motor=Rinser") == 0);
  r.advance(100);  // Standby notice is still unsent when the machine takes over.
  feedUsb(usb, "@clear\n"); drainUsb(usb);
  feedUsb(usb, "@trigger s2 1\n"); drainUsb(usb); r.advance(2000);
  assert(notices(usb).empty());
  feedUsb(usb, "status\n"); drainUsb(usb);
  // A partial human command cannot hide an unrelated asynchronous fault.
  feedUsb(usb, "sta"); r.c.linkFault();
  assert(notices(usb) == "[event] FAULT LinkFault\r\n");
  feedUsb(usb, "tus\n"); assert(drainUsb(usb).find("FAULT LinkFault") == 0);
  feedUsb(usb, "clear\n"); drainUsb(usb);
  for (unsigned i = 0; i < 100; ++i) {
    assert(r.c.execute(trigger(11, 1)) == None); r.advance(250);
  }
  r.c.linkFault();
  const auto burst = notices(usb);
  assert(burst.find("[event] Earlier events dropped | check status\r\n") == 0);
  assert(burst.find("[event] FAULT LinkFault\r\n") != std::string::npos);
  assert(!r.hw.active && notices(usb).empty());
}
static void testBoundedUsbOutput() {
  Rig r; UsbConsole usb(r.c); usb.begin();
  const std::string boot = drainUsb(usb);
  assert(boot.size() < 640);
  assert(boot.find("Manual speed is HIGH from 0.5 to 20 s after reset, then LOW.") != std::string::npos);
  for (unsigned i = 0; i < 10000; ++i) {
    feedUsb(usb, "@help\n");
    feedUsb(usb, "@status\n");
    assert(usb.hasOutput() && !usb.canReceive());
    const auto text = drainUsb(usb);
    assert(text.size() < 640 && text.find("kind=reply cmd=help") != std::string::npos);
    usb.service();
    const auto reply = drainUsb(usb);
    assert(reply.find("kind=reply cmd=status") == 0);
    assert(reply.find("commissioned=1\r\n") == reply.size() - strlen("commissioned=1\r\n"));
    assert(usb.canReceive() && !usb.hasOutput());
  }
  r.advance(60000); usb.service(); assert(!usb.hasOutput() && !r.hw.starts);
}
static void testUsbRepliesAndAbort() {
  Rig r; UsbConsole usb(r.c); usb.begin();
  std::string bootPrefix;
  for (unsigned i = 0; i < 12; ++i) {
    bootPrefix += usb.outputByte(); usb.consumeOutput();
  }
  feedUsb(usb, "@trigger Milk1 0.1\n");
  assert(r.c.busy() && !r.hw.starts);
  const std::string boot = bootPrefix + drainUsb(usb);
  assert(boot.find("Motor Board Controller 2 (115200 baud)") == 0);
  assert(boot.find("Boot | IDLE\r\n") != std::string::npos);
  usb.service();
  const std::string accepted = drainUsb(usb);
  assert(accepted.find("kind=reply cmd=trigger ack=accepted") == 0);
  assert(accepted.find("status=1 phase=2") != std::string::npos);
  assert(accepted.find("channel=16 scale=1") != std::string::npos);
  assert(accepted.find("commissioned=1\r\n") != std::string::npos);
  r.advance(100);  // Relay has changed; output will be due at 150 ms.
  feedUsb(usb, "@status\n");
  // ABORT must stop a due start while the STATUS reply is still unsent.
  r.hw.now += 50;
  feedUsb(usb, "@abort\n");
  assert(r.c.fault() == Aborted && r.hw.starts == 0);
  assert(!usb.canReceive());
  const std::string oldStatus = drainUsb(usb);
  assert(oldStatus.find("cmd=status ack=state") != std::string::npos);
  assert(oldStatus.find("status=1 phase=3") != std::string::npos);
  usb.service();
  const std::string aborted = drainUsb(usb);
  assert(aborted.find("cmd=abort ack=state") != std::string::npos);
  assert(aborted.find("rc=1 error=8 error_name=Aborted") != std::string::npos);
  assert(aborted.find("status=6 phase=6") != std::string::npos);
  r.advance(1000); assert(!r.hw.starts && !usb.hasOutput());
  feedUsb(usb, "@status\n");
  assert(drainUsb(usb).find("error=8 error_name=Aborted") != std::string::npos);
  feedUsb(usb, "@clear\n");
  assert(drainUsb(usb).find("cmd=clear ack=ok") != std::string::npos);
  assert(!r.hw.starts);
}
static void testUsbBusyAndCompletion() {
  Rig r; UsbConsole usb(r.c); usb.begin(); drainUsb(usb);
  feedUsb(usb, "@trigger Sauce1 0.1 speed\n");
  feedUsb(usb, "@rinse 2\n");  // Old start acknowledgement remains queued.
  assert(r.c.channel() == 1);
  r.advance(250); assert(!r.c.busy() && r.hw.starts == 1);
  drainUsb(usb); usb.service();
  const auto busy = drainUsb(usb);
  assert(busy.find("cmd=rinse ack=rejected") != std::string::npos);
  assert(busy.find("error=1 error_name=Busy") != std::string::npos);
  r.advance(1000); assert(!r.c.busy() && r.hw.starts == 1);
  feedUsb(usb, "@status\n");
  const auto done = drainUsb(usb);
  assert(done.find("cmd=status ack=state") != std::string::npos);
  assert(done.find("status=0 phase=0") != std::string::npos);
  assert(done.find("channel=1 scale=1") != std::string::npos);
  assert(done.find("elapsed_x10=2") != std::string::npos);
  feedUsb(usb, "@rinse 0.3\n");
  assert(drainUsb(usb).find("channel=23 scale=0") != std::string::npos);
  r.advance(449); assert(r.hw.active == 23);
  r.advance(1); assert(!r.hw.active);
}
static void testUsbHelpFaultsAndInvalid() {
  Rig r; UsbConsole usb(r.c); usb.begin();
  const auto boot = drainUsb(usb);
  assert(boot.find("<motor> = Sauce1..15 or Milk1..7\r\n") != std::string::npos);
  assert(boot.find("For g, % and s, 20 = 20.0. Events print automatically.") != std::string::npos);
  assert(boot.find("Boot | IDLE\r\n") != std::string::npos);
  assert(boot.find("kind=") == std::string::npos);
  assert(!r.hw.starts && r.hw.relays == 1 && r.hw.high && !r.hw.armedTarget && !r.c.busy());
  for (const char* command : {"help\n", "  HELP \t\n", "list\n"}) {
    feedUsb(usb, command);
    const auto text = drainUsb(usb);
    assert(text.size() < 640);
    assert(text.find("pin") == std::string::npos);
    for (size_t i = 1; i < text.size(); ++i)
      assert(text[i - 1] != 'D' || text[i] < '0' || text[i] > '9');
    assert(text.find("kind=") == std::string::npos && text.find("x10") == std::string::npos);
    if (text.find("Motor Board Controller") == 0)
      assert(text == boot.substr(0, boot.find("Boot |")));
    else {
      assert(text.find("Channels 1-15   Sauce1..Sauce15 (s1..s15)\r\n"
                       "Channels 16-22  Milk1..Milk7 (m1..m7)\r\n"
                       "Channel 23      Rinser (use rinse)\r\n") == 0);
    }
  }
  assert(!r.hw.starts && !r.c.busy());
  feedUsb(usb, "trigger Milk1 10");
  feedUsb(usb, "\x18\n");  // Host synchronization poisons any stale partial start.
  assert(drainUsb(usb).find("cmd=invalid ack=rejected usb=2 prefix=@") != std::string::npos);
  assert(!r.c.busy());
  feedUsb(usb, (std::string(200, 'x') + "\n").c_str());
  assert(drainUsb(usb).find("Invalid command. Type help.\r\n") != std::string::npos);
  feedUsb(usb, "trigger Milk1 5\r"); drainUsb(usb);
  feedUsb(usb, "\n"); assert(!usb.hasOutput());
  r.advance(150); assert(r.hw.active == 16);
  r.hw.input.leak1 = true; r.c.tick(); r.advance(3000);
  feedUsb(usb, "@status\n");
  const auto fault = drainUsb(usb);
  assert(fault.find("error=3 error_name=LeakFault") != std::string::npos);
  assert(fault.find("status=3 phase=6 phase_name=fault") != std::string::npos);
  feedUsb(usb, "@abort\n");
  const auto keptFault = drainUsb(usb);
  assert(keptFault.find("cmd=abort ack=state") != std::string::npos);
  assert(keptFault.find("error=3 error_name=LeakFault status=3 phase=6") != std::string::npos);
  assert(!r.hw.active && r.c.fault() == LeakFault);
}
static void testResetAndOperatorConsole() {
  Rig r; UsbConsole usb(r.c); usb.begin(); drainUsb(usb);
  feedUsb(usb, "rinse 10\n");
  assert(drainUsb(usb) == "rinse accepted | duration=10.0 s\r\n");
  r.advance(7800); assert(r.hw.active == 23);
  feedUsb(usb, "status\n");
  assert(drainUsb(usb) == "RUNNING | speed=HIGH | motor=Rinser | elapsed=7.8 s | Sauce scale=not checked | Milk scale=not checked\r\n");
  feedUsb(usb, "abort\n");
  assert(drainUsb(usb) == "FAULT Aborted | motor=Rinser | elapsed=7.8 s\r\n");
  feedUsb(usb, "rinse 5\n");
  assert(drainUsb(usb) == "rinse rejected | Aborted\r\n" && !r.hw.active);
  for (int i = 0; i < 3; ++i) {
    r.hw.high = r.hw.sounding = false;  // setup() preloads both outputs LOW.
    r.hw.now = r.hw.offAt = 0;
    Controller restart(r.hw); restart.begin();
    UsbConsole console(restart); console.begin();
    assert(drainUsb(console).find("Boot | IDLE\r\n") != std::string::npos);
    assert(restart.fault() == None && !restart.channel() && restart.nextId() == 2);
    r.hw.now = 499; restart.tick(); console.service();
    assert(!r.hw.high && !console.hasOutput());
    feedUsb(console, "status\n"); assert(drainUsb(console) == "IDLE | speed=LOW | Sauce scale=online | Milk scale=online\r\n");
    ++r.hw.now; restart.tick(); console.service();
    assert(r.hw.high && drainUsb(console) == "Manual speed=HIGH\r\n");
    r.hw.now = 19999; restart.tick(); console.service();
    assert(r.hw.high && !console.hasOutput());
    feedUsb(console, "status\n"); assert(drainUsb(console) == "IDLE | speed=HIGH | Sauce scale=online | Milk scale=online\r\n");
    ++r.hw.now; restart.tick(false); console.service();
    assert(!r.hw.high && drainUsb(console) == "Manual speed=LOW\r\n");
    console.service();
    assert(!console.hasOutput() && !r.hw.active && r.hw.starts == 1 && r.hw.saves == 1);
    if (i == 2) assert(restart.execute(rinse()) == None);  // No clear required.
  }
  Rig dose; UsbConsole display(dose.c); display.begin(); drainUsb(display);
  feedUsb(display, "dispense Milk1 120 50 50 45\n");
  assert(drainUsb(display) == "dispense accepted | motor=Milk1 | target=120.0 g | timeout=45.0 s\r\n");
  dose.advance(3250); dose.hw.sample.weightX10 = 123; dose.advance(50);
  feedUsb(display, "status\n");
  assert(drainUsb(display) == "RUNNING | speed=HIGH | motor=Milk1 | weight=12.3 g | elapsed=3.3 s | Sauce scale=not checked | Milk scale=ready\r\n");
  feedUsb(display, "abort\n"); drainUsb(display);
  feedUsb(display, "clear\n"); assert(drainUsb(display) == "Cleared | IDLE\r\n");
  // Clearing a fault during motor coast does not bypass the relay delay.
  feedUsb(display, "status\n"); assert(drainUsb(display) == "IDLE | speed=HIGH | Sauce scale=online | Milk scale=online\r\n");
  dose.advance(kMotorOffBeforeRelayMs);
  feedUsb(display, "status\n"); assert(drainUsb(display) == "IDLE | speed=LOW | Sauce scale=online | Milk scale=online\r\n");
  Fake wet; wet.input.leak1 = true;
  Controller blocked(wet); blocked.begin(); UsbConsole warning(blocked); warning.begin();
  assert(drainUsb(warning).find("Boot | IDLE\r\n") != std::string::npos);
  wet.now = 500; blocked.tick(); assert(!wet.high && !wet.active);
  wet.now = 3000; blocked.tick(); warning.service();
  assert(drainUsb(warning) == "[event] FAULT LeakFault | Manual HIGH blocked | leak sensor 1\r\n");
}
static void testScaleStatusAndReadyStart() {
  for (const char* s : {"dispense sauce4 100 90 98 20\n", "dispense sauce4 100.0 90.0 98.0 20.0\n"}) {
    Rig whole; UsbConsole monitor(whole.c);
    feedUsb(monitor, s);
    assert(drainUsb(monitor) == "dispense accepted | motor=Sauce4 | target=100.0 g | timeout=20.0 s\r\n");
    whole.advance(19999); assert(whole.hw.active == 4);
    whole.advance(1); assert(whole.c.extraLow() && !whole.hw.active);
    whole.advance(550); assert(whole.hw.active == 4 && !whole.hw.high);
    feedUsb(monitor, "status\n");
    assert(drainUsb(monitor).find("RUNNING | speed=LOW | timeout extension | motor=Sauce4") == 0);
    whole.advance(3000); assert(whole.c.fault() == Timeout && !whole.hw.active);
  }
  Rig fractional(true, UINT32_MAX - 900);
  UsbConsole console(fractional.c);
  for (const char* invalid : {"dispense s4 100 90 98 0.9\n","dispense s4 100 90 98 600.1\n"}) {
    feedUsb(console, invalid);
    assert(drainUsb(console) == "dispense rejected | BadArgs\r\n" && !fractional.hw.saves);
  }
  feedUsb(console, "dispense s4 100.5 90 98 3.5\n");
  assert(drainUsb(console) == "dispense accepted | motor=Sauce4 | target=100.5 g | timeout=3.5 s\r\n");
  fractional.advance(3499); assert(fractional.hw.active == 4);
  fractional.advance(1); assert(fractional.c.extraLow() && !fractional.hw.active);
  fractional.advance(3550); assert(fractional.c.fault() == Timeout && !fractional.hw.active);

  Rig r; UsbConsole usb(r.c); usb.begin(); drainUsb(usb);
  r.hw.connections[0] = ScaleState::NoReply;
  feedUsb(usb, "status\n");
  assert(drainUsb(usb) == "IDLE | speed=HIGH | Sauce scale=online | Milk scale=no reply\r\n");
  assert(!r.hw.saves && !r.hw.starts && !r.hw.armedScale && !r.hw.cancels);
  r.hw.readyAfterMs = 350;
  feedUsb(usb, "dispense sauce4 100 90 98 20\n");
  assert(drainUsb(usb) == "dispense accepted | motor=Sauce4 | target=100.0 g | timeout=20.0 s\r\n");
  assert(r.hw.armedScale == 2 && r.hw.armedTarget == 1000 && r.hw.saves == 1);
  feedUsb(usb, "@status\n");
  assert(drainUsb(usb).find("sauce_scale=waiting milk_scale=unchecked") != std::string::npos);
  r.advance(100);
  feedUsb(usb, "status\n");
  assert(drainUsb(usb).find("Sauce scale=taring | Milk scale=not checked") != std::string::npos);
  assert(r.hw.reads == 2 && r.hw.probes[0] == 1 && r.hw.probes[1] == 1);
  r.advance(349); assert(r.c.phase() == Phase::Taring && !r.hw.starts);
  r.advance(1); assert(r.c.phase() == Phase::DeadTime && !r.hw.starts);
  r.advance(149); assert(!r.hw.starts);
  r.advance(1); assert(r.hw.high && r.hw.active == 4);
  r.hw.sample.weightX10 = 899; r.advance(50); assert(r.hw.high && r.hw.active == 4);
  r.hw.sample.weightX10 = 900; r.advance(50); assert(!r.hw.active && r.hw.high);
  r.advance(549); assert(!r.hw.active && !r.hw.high);
  r.advance(1); assert(r.hw.active == 4 && !r.hw.high);
  r.hw.sample.weightX10 = 980; r.advance(50); assert(r.hw.active == 4);
  r.hw.sample.weightX10 = 1000; r.advance(50); assert(!r.hw.active);
  r.advance(501); assert(!r.c.busy() && !r.c.fault() && r.hw.cancels == 1);

  Rig milk; milk.hw.readyAfterMs = 4000;
  assert(milk.c.execute(dispense()) == None && milk.hw.armedScale == 1);
  milk.advance(4249); assert(!milk.hw.starts);
  milk.advance(1); assert(milk.hw.active == 16 && milk.hw.high);

  Rig fail; UsbConsole debug(fail.c); debug.begin(); drainUsb(debug);
  fail.hw.armOk = false;
  feedUsb(debug, "dispense sauce4 100 90 98 20\n");
  assert(drainUsb(debug) == "dispense rejected | ScaleFault | Sauce scale tare request failed\r\n");
  fail.advance(1);
  fail.hw.connections[1] = ScaleState::NoReply;
  feedUsb(debug, "status\n");
  assert(drainUsb(debug).find("Sauce scale=no reply | Milk scale=online") != std::string::npos);
  fail.hw.connections[1] = ScaleState::Online;
  feedUsb(debug, "status\n");
  const auto recovered = drainUsb(debug);
  assert(recovered.find("FAULT ScaleFault | tare request failed") == 0);
  assert(recovered.find("Sauce scale=online | Milk scale=online") != std::string::npos);
  feedUsb(debug, "dispense milk1 100 90 98 20\n");
  assert(drainUsb(debug).find("Sauce scale tare request failed (latched)") != std::string::npos);
  assert(!fail.hw.starts && fail.c.fault() == ScaleFault && fail.hw.saves == 1);
  feedUsb(debug, "clear\n"); drainUsb(debug);
  assert(fail.c.scaleIssue() == ScaleIssue::None && !fail.hw.starts);
}
static void testTareNoise() {
  // Match the measured noise on both scales. Cross millis() rollover between
  // tare and pump enable, with a single outlier among the first three samples.
  for (uint16_t id : {22, 24, 11}) {
    Rig r(true, UINT32_MAX - 3600);
    assert(r.c.execute(dispense(id)) == None);
    r.advance(2950);
    for (uint16_t weight : {3, 5, 6, 5, 4, 5}) {
      r.hw.sample.weightX10 = weight;
      r.advance(50);
      assert(!r.hw.starts && r.c.fault() == None);
    }
    assert(r.c.phase() == Phase::DeadTime);
    r.advance(149); assert(!r.hw.starts);
    r.advance(1);
    assert(r.hw.active == channelFromId(id) && r.hw.starts == 1 && r.c.weight() == 5);
    assert(r.hw.armedScale == (id == 24 ? 2 : 1) && !r.hw.cancels && r.hw.saves == 1);
    // A reading over the zero tolerance after startup is ingredient weight.
    r.hw.sample.weightX10 = 6; r.advance(50);
    assert(r.c.phase() == Phase::Running && r.c.weight() == 6 && r.hw.starts == 1);
  }
  // The wider tolerance must never bypass the cutoff on a tiny dose.
  Rig tiny;
  auto c = dispense(); c.targetX10 = 5;
  assert(tiny.c.execute(c) == None);
  tiny.hw.sample.weightX10 = 5; tiny.advance(3000);
  assert(tiny.c.scaleIssue() == ScaleIssue::PreStartCutoff && !tiny.hw.starts);
}
static void testZeroRetry() {
  // Disturb the scale during motor-off delay, at relay selection, and on
  // the exact fresh sample that would otherwise enable the motor.
  for (uint32_t at : {3150u, 3200u, 3250u}) {
    Rig r(true, UINT32_MAX - 3700);
    auto c = dispense(24);
    c.seq = 1;
    assert(r.c.execute(c, true) == None);
    r.advance(at - 1);
    r.hw.sample.weightX10 = 6; r.advance(1);
    assert(r.c.phase() == Phase::Taring && r.c.fault() == None && !r.hw.starts);
    assert(!r.hw.sounding && r.c.weight() == 6 && r.hw.armedScale == 2);
    assert(r.c.execute(c, true) == Busy && r.c.execute(cmd(Clear)) == Busy);
    r.hw.sample.weightX10 = 5; r.advance(100);  // Two good readings.
    r.hw.frozen = true; r.advance(50);       // A duplicate must not count.
    assert(r.c.phase() == Phase::Taring && !r.hw.high);
    r.hw.frozen = false;
    r.hw.sample.weightX10 = 6; r.advance(50);  // Start the count over again.
    r.hw.sample.weightX10 = 0; r.advance(149);
    assert(!r.hw.starts && r.c.phase() == Phase::Taring);
    r.advance(1); assert(r.c.phase() == Phase::DeadTime);
    r.advance(149); assert(!r.hw.starts);
    r.advance(1); assert(r.hw.starts == 1 && r.hw.active == 4 && r.hw.high);
    assert(!r.hw.cancels && r.hw.saves == 1 && r.c.nextId() == 2 && r.c.lastModbusId() == 1);
  }
  Rig timeout;
  auto c = dispense(); c.timeoutX10 = 34;
  assert(timeout.c.execute(c) == None); timeout.advance(3200);
  timeout.hw.sample.weightX10 = 6; timeout.advance(199);
  assert(timeout.c.phase() == Phase::Taring && !timeout.hw.starts);
  timeout.advance(1); assert(timeout.c.fault() == Timeout && !timeout.hw.starts);
  Rig noisy; assert(noisy.c.execute(dispense()) == None); noisy.advance(3200);
  noisy.hw.sample.weightX10 = 6; noisy.advance(1799);
  assert(noisy.c.phase() == Phase::Taring && !noisy.hw.starts && !noisy.hw.high);
  noisy.advance(1); assert(noisy.c.scaleIssue() == ScaleIssue::TareTimeout && !noisy.hw.starts);
  Rig stop; assert(stop.c.execute(dispense()) == None); stop.advance(3200);
  stop.hw.sample.weightX10 = 6; stop.advance(50);
  assert(stop.c.execute(cmd(Abort)) == Aborted);
  stop.hw.sample.weightX10 = 0; stop.advance(1000);
  assert(!stop.hw.starts && stop.hw.cancels == 1 && stop.c.fault() == Aborted);
  Rig stale; assert(stale.c.execute(dispense()) == None); stale.advance(3200);
  stale.hw.sample.weightX10 = 6; stale.advance(50);
  stale.hw.frozen = true; stale.advance(250);
  assert(stale.c.scaleIssue() == ScaleIssue::Stale && !stale.hw.starts);
  Rig hit; assert(hit.c.execute(dispense()) == None); hit.advance(3200);
  hit.hw.sample.flags |= scale_v2::Hit; hit.advance(50);
  assert(hit.c.fault() == ScaleFault && hit.c.scaleIssue() == ScaleIssue::PreStartCutoff && !hit.hw.starts);
  Rig cutoff; assert(cutoff.c.execute(dispense()) == None); cutoff.advance(2999);
  cutoff.hw.sample.weightX10 = 1000; cutoff.advance(1);
  UsbConsole console(cutoff.c);
  feedUsb(console, "status\n");
  assert(drainUsb(console).find("FAULT ScaleFault | cutoff reached before motor start") == 0);
  assert(!cutoff.hw.starts);
}
static void testFreshSamples() {
  for (uint32_t stopAt : {0u, 3050u, 3100u, 3250u, 3300u}) {
    Rig r; assert(r.c.execute(dispense()) == None);
    if (!stopAt) r.hw.readyAfterMs = 0;
    r.advance(stopAt);
    r.hw.frozen = true;
    const unsigned starts = r.hw.starts;
    r.advance(1000);
    assert(!r.hw.active && r.hw.starts == starts && r.c.fault() == ScaleFault);
    assert(r.hw.cancels == 1);
  }
  Rig pause; beginSlowdown(pause);
  pause.advance(500);
  pause.hw.frozen = true;
  pause.advance(50); assert(!pause.hw.active && pause.hw.starts == 1);
  pause.advance(200); assert(pause.c.fault() == ScaleFault && pause.hw.starts == 1);
  Rig late; startDispense(late);
  late.advance(249, false); late.hw.readDelay = 4; late.c.tick();
  assert(!late.hw.active && late.c.fault() == ScaleFault);
  Rig counter; startDispense(counter);
  --counter.hw.sample.number; --counter.hw.sample.number;
  counter.advance(50); assert(counter.c.fault() == ScaleFault);
  Rig wrap; wrap.hw.sample.number = 65532; startDispense(wrap);
  wrap.hw.sample.dose++; wrap.advance(50); assert(wrap.c.fault() == ScaleFault);
  Rig tare; assert(tare.c.execute(dispense()) == None);
  tare.hw.sample.flags = 0; tare.advance(4999);
  assert(!tare.hw.starts && tare.c.busy());
  tare.advance(1); assert(tare.c.fault() == ScaleFault);
  // Installed v2 Nanos keep Under set even after the weight turns positive.
  Rig legacy;
  legacy.hw.sample.flags |= scale_v2::Under;
  startDispense(legacy);
  assert(legacy.c.hasWeight() && legacy.c.weight() == 0);
  legacy.hw.sample.weightX10 = 123; legacy.advance(50);
  assert(legacy.hw.active && legacy.c.weight() == 123);
  legacy.hw.sample.weightX10 = 500; legacy.advance(50);
  assert(!legacy.hw.active && legacy.c.phase() == Phase::DeadTime);
  legacy.hw.sample.flags |= scale_v2::Hit; legacy.advance(50);
  assert(!legacy.hw.active && legacy.c.phase() == Phase::Finishing);
  legacy.advance(500); assert(!legacy.c.busy() && legacy.c.fault() == None);
  for (uint8_t bad : {scale_v2::Failure, uint8_t(scale_v2::Over | scale_v2::Failure),
                      uint8_t(scale_v2::Under | scale_v2::Failure), uint8_t(0x80)}) {
    Rig r; startDispense(r); r.hw.sample.flags |= bad; r.advance(50);
    assert(!r.hw.active && r.c.fault() == ScaleFault);
  }
  Rig unhealthy; startDispense(unhealthy);
  unhealthy.hw.sample.flags = scale_v2::Ready | scale_v2::Under;
  unhealthy.advance(50);
  assert(!unhealthy.hw.active && unhealthy.c.fault() == ScaleFault);
}
static void testOverLoad() {
  Rig r; startDispense(r);
  r.hw.sample.weightX10 = 123; r.advance(50);
  r.hw.sample.weightX10 = 9990;
  r.hw.sample.flags |= scale_v2::Over | scale_v2::Hit | scale_v2::Under;
  r.advance(50);
  assert(!r.hw.active && r.c.phase() == Phase::Fault && r.c.fault() == OverLoad);
  assert(r.c.weight() == 123);  // The clipped value cannot replace the last valid reading.
  expectBeeps(r, 3, 50);
  r.hw.sample.flags = scale_v2::Valid; r.hw.sample.weightX10 = 0;
  r.advance(1000); assert(!r.hw.active && r.hw.starts == 1 && r.hw.cancels == 1);
  UsbConsole usb(r.c);
  feedUsb(usb, "status\n");
  assert(drainUsb(usb).find("FAULT OverLoad | motor=Milk1 | weight>999.0 g") == 0);
  feedUsb(usb, "dispense sauce4 100 90 98 20\n");
  assert(drainUsb(usb) == "dispense rejected | OverLoad | Milk scale >999.0 g (latched)\r\n");
  feedUsb(usb, "@status\n");
  assert(drainUsb(usb).find("error=14 error_name=OverLoad status=10 phase=6") != std::string::npos);
  uint8_t out[27];
  for (auto op : {Status, Abort}) {
    assert(transact(r, frame({op, 0}), out) == 27);
    assert(out[4] == 1 && out[6] == 14 && out[8] == 10 && out[18] == 6);
  }
  assert(r.c.execute(rinse()) == OverLoad && r.hw.saves == 1);
  assert(r.c.execute(cmd(Clear)) == None && r.c.phase() == Phase::Idle && !r.hw.active);
  // The flag persists if the weight has already fallen between two polls.
  for (int stage = 0; stage < 3; ++stage) {
    Rig x;
    if (stage == 0) {
      assert(x.c.execute(dispense(24)) == None); x.advance(2999);
    } else if (stage == 1) {
      beginSlowdown(x);
    } else {
      startDispense(x); x.hw.sample.weightX10 = 1000; x.advance(50);
      assert(x.c.phase() == Phase::Finishing);
    }
    x.hw.sample.flags |= scale_v2::Over | scale_v2::Hit;
    const unsigned starts = x.hw.starts;
    x.advance(1000);
    assert(x.c.fault() == OverLoad && !x.hw.active && x.hw.starts == starts);
  }
}
static void testTransactions() {
  Rig r; uint8_t out[31];
  const auto status = frame({Status,0}, 0x100, 13);
  const auto start = frame({Trigger,1,11,1,0});
  assert(transact(r, status, out, 31) == 31 && out[26] == 1 && !out[28]);
  assert(transact(r, frame({Trigger,0,11,1,0}), out) == 27 && out[6] == SequenceError);
  assert(transact(r, start, out) == 27 && out[6] == None);
  r.advance(250); assert(r.hw.starts == 1 && r.hw.saves == 1);
  assert(transact(r, status, out, 31) == 31 && out[26] == 2 && out[28] == 1);
  assert(transact(r, start, out) == 27 && out[6] == SequenceError);
  assert(transact(r, frame({Clear,0}), out) == 27 && out[6] == None);
  assert(transact(r, start, out) == 27 && out[6] == SequenceError);
  assert(transact(r, frame({Rinse,2,1}), out) == 27 && out[6] == None);
  r.advance(150); assert(r.hw.saves == 2 && r.hw.starts == 2 && r.hw.active == 23);
  r.hw.high = r.hw.sounding = false; Controller reboot(r.hw); reboot.begin();
  assert(!r.hw.active && reboot.fault() == None && reboot.nextId() == 3);
  assert(reboot.lastModbusId() == 0 && !reboot.busy() && reboot.channel() == 0);
  r.hw.now += 500; reboot.tick(); assert(r.hw.high && !r.hw.active && r.hw.starts == 2);
  auto repeated = rinse(); repeated.seq = 2;
  assert(reboot.execute(repeated, true) == SequenceError && r.hw.high);
  repeated.seq = 3;
  assert(reboot.execute(repeated, true) == None && reboot.busy());
  Rig failed; failed.hw.saveOk = false;
  assert(failed.hw.high && failed.c.execute(rinse()) == Interrupted);
  assert(!failed.hw.high && !failed.hw.starts);
  assert(failed.c.execute(cmd(Clear)) == Interrupted);
  failed.hw.saveOk = true;
  assert(failed.c.execute(cmd(Clear)) == None && failed.hw.saves == 1);
  Fake rollover; rollover.next = 65535;
  Controller c(rollover); c.begin(); rollover.now = 500;
  auto op = rinse(); op.seq = 65535;
  assert(c.execute(op, true) == None && c.nextId() == 1);
}
static void testLongUptimeAndFragments() {
  for (uint32_t offset : {0u, 1u, 499u, 500u}) {
    Rig r; r.advance(20000);
    r.hw.now = offset; r.c.tick();
    assert(!r.hw.high && r.c.execute(cmd(Clear)) == None);
    assert(r.c.execute(trigger()) == None);
  }
  Rig r(true, UINT32_MAX - 800);
  UsbConsole usb(r.c); usb.begin(); drainUsb(usb);
  feedUsb(usb, "trigger Milk1 0.1"); r.advance(kUsbLineDeadlineMs);
  usb.service();
  feedUsb(usb, "rinse 1\n");
  assert(drainUsb(usb) == "Invalid command. Type help.\r\n");
  assert(!r.hw.starts && !r.c.busy());
  feedUsb(usb, "rinse 1\n"); r.advance(150); assert(r.hw.active == 23);
  r.c.linkFault(); assert(!r.hw.active && r.c.fault() == LinkFault);
  r.advance(500); assert(!r.hw.high && r.c.fault() == LinkFault);
}
static void testJournal() {
  struct Memory {
    uint8_t data[4096];
    int remaining = -1;
    Memory() { memset(data, 255, sizeof(data)); }
    uint8_t read(int addr) { return data[addr]; }
    void update(int addr, uint8_t v) {
      if (!remaining) return;
      if (remaining > 0) --remaining;
      data[addr] = v;
    }
  } mem;
  OperationJournal<Memory> journal(mem);
  assert(journal.restoreNextId() == 1);
  for (uint32_t i = 0; i < 66000; ++i) {
    const uint16_t id = i % 65535 + 1;
    assert(journal.saveNextId(id));
    if (i % 500 == 0 || i == 65535 || i == 65536) {
      OperationJournal<Memory> reboot(mem);
      assert(reboot.restoreNextId() == id);
    }
  }
  assert(journal.restoreNextId() == 465);
  mem.data[((66000 - 1) % 512) * 8] = 0xA5;  // Pending record from prior firmware.
  assert(journal.restoreNextId() == 465);
  for (int limit = 0; limit < 9; ++limit) {
    Memory failed = mem;
    OperationJournal<Memory> test(failed);
    assert(test.restoreNextId() == 465);
    failed.remaining = limit;
    assert(!test.saveNextId(466));
    OperationJournal<Memory> reboot(failed);
    assert(reboot.restoreNextId() == 465);
  }
  assert(journal.saveNextId(466) && journal.restoreNextId() == 466);
  mem.data[(66000 % 512) * 8 + 6] ^= 1;
  assert(journal.restoreNextId() == 465);
}
// Optional long run. Advance in poll intervals so 115 days fit a host test.
static void stressDose(Rig& r, uint32_t index) {
  const uint8_t channel = 1 + index % 22;
  const unsigned starts = r.hw.starts;
  const unsigned pulses = r.hw.pulses;
  r.hw.sample = {0, 0, 0, scale_v2::Valid};
  auto poll = [&r](int count) {
    while (count--) { r.hw.now += 50; r.c.tick(); }
  };
  assert(r.c.execute(dispense(idFromChannel(channel))) == None);
  poll(62);
  assert(r.c.phase() == Phase::DeadTime && !r.hw.active);
  poll(3);
  assert(r.hw.active == channel && r.hw.high);
  r.hw.sample.weightX10 = 500;
  poll(1);
  assert(!r.hw.active && r.c.phase() == Phase::DeadTime);
  poll(10);
  assert(!r.hw.active && !r.hw.high);
  poll(1);
  assert(r.hw.active == channel && !r.hw.high);
  r.hw.sample.weightX10 = 1000;
  poll(1);
  assert(!r.hw.active && r.c.phase() == Phase::Finishing);
  poll(10);
  assert(r.c.phase() == Phase::Idle && r.c.fault() == None);
  assert(r.hw.sounding && r.hw.pulses == pulses + 1);
  assert(!r.hw.active && r.hw.starts == starts + 2 && r.hw.saves == r.hw.starts / 2);
  uint16_t regs[11];
  r.c.result(None, 0, regs);
  assert(regs[5] == 44 && regs[4] == 1000 && regs[8] == channel);
}
static void testStress() {
  Rig r;
  r.c.enableEvents(true);
  const EventKind expected[] = {EventKind::Taring, EventKind::TareReady, EventKind::Relay,
                                EventKind::Running, EventKind::Slowdown, EventKind::Relay,
                                EventKind::Running, EventKind::Cutoff, EventKind::Complete};
  unsigned wraps = 0;
  for (uint32_t i = 0; i < 1000000; ++i) {
    const uint32_t before = r.hw.now;
    stressDose(r, i);
    Event event;
    for (auto kind : expected) {
      assert(r.c.nextEvent(event) && event.kind == kind && !event.missed && !event.earlier);
      assert(event.channel == 1 + i % 22);
    }
    assert(!r.c.nextEvent(event));
    r.hw.now += 50; r.c.tick();
    assert(!r.hw.sounding);
    r.hw.now += 5550;
    r.c.tick();
    assert(r.hw.now - before == 10000);
    if (r.hw.now < before) ++wraps;
  }
  assert(wraps == 2 && r.hw.starts == 2000000 && r.hw.reads == 88000000);
  assert(r.hw.cancels == 1000000 && r.hw.saves == 1000000);
  for (uint32_t offset = 0; offset <= 4400; ++offset) {
    Rig wrap(true, UINT32_MAX - 500 - offset);
    stressDose(wrap, offset);
  }
  puts("PASS: 1,000,000 doses, 9,000,000 events, 115.74 simulated days, two wraps and 4,401 rollover positions");
}
int main(int argc, char** argv) {
  if (argc == 2 && !strcmp(argv[1], "--stress")) { testStress(); return 0; }
  testMapping(); testCommissioningAndValidation(); testInterlockAndTiming();
  testFaultsEveryPhase(); testFaultDebounce(); testPendingFaultGuards();
  testScaleAndTare(); testScaleStatusAndReadyStart(); testDispenseAndNoRestart();
  testSlowdownStops(); testDispenseTimeoutLow(); testDispenseTimeoutStops();
  testStarvationAndWrap(); testModbus(); testReceiveAndCli(); testFuzz();
  testManualStartupWindow(); testManualCommandHandoff(); testManualLowAfterRun();
  testBuzzerStartupAndUsb(); testBuzzerRunsAndStops(); testBuzzerOneShotAlarms();
  testTimedStartDeadline(); testBoundedUsbOutput();
  testUsbDispenseEvents(); testUsbFaultEvents(); testUsbEventTraffic();
  testUsbRepliesAndAbort(); testUsbBusyAndCompletion(); testUsbHelpFaultsAndInvalid();
  testResetAndOperatorConsole(); testTareNoise(); testZeroRetry(); testFreshSamples(); testOverLoad();
  testTransactions(); testLongUptimeAndFragments(); testJournal();
  puts("PASS: 38 test groups, including live events, automatic LOW timeout, overload, zero retries, tare timing, debounce, USB and 60,000 malformed/random Modbus frames");
}
