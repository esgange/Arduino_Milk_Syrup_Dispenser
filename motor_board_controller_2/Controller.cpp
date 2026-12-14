#include "Controller.h"

namespace mbc2 {
void Controller::begin() {
  hw_.outputsOff();
  phase_ = Phase::Idle;
  fault_ = None;
  healthy_ = false;
  started_ = false;
  // setup() has initialized the relay and all motor pins LOW.
  railHigh_ = false;
  startup_ = commissioned_;
  checkInputs();
}

void Controller::selectRail(bool high) {
  if (railHigh_ == high) return;
  hw_.selectRail(high);
  railHigh_ = high;
}

void Controller::cancelStartup() {
  if (!startup_) return;
  startup_ = false;
  selectRail(false);  // No Mega-controlled load has started in this window.
}

void Controller::latch(Error error) {
  cancelStartup();
  hw_.outputsOff();
  // Repeated fault samples must not restart the relay release timer.
  if (busy()) {
    phaseAt_ = hw_.nowMs();
    elapsedMs_ = phaseAt_ - startedAt_;
  }
  phase_ = Phase::Fault;
  if (fault_ == None) fault_ = error;  // Preserve the first fault.
}

bool Controller::checkInputs() {
  const Inputs input = hw_.inputs();
  if (input.motorFault || input.leak) {
    healthy_ = false;
    latch(input.leak ? LeakFault : MotorFault);
    return false;
  }
  if (!healthy_) {
    healthy_ = true;
    healthySince_ = hw_.nowMs();
  }
  return true;
}

Error Controller::validate(const Command& c) {
  switch (c.opcode) {
    case Status: case Clear: case Abort: return None;
    case Dispense:
      if (!channelFromId(c.motorId) || !c.targetX10 || c.targetX10 > kMaxTargetX10 ||
          c.slowPctX10 > 1000 || c.softPctX10 > 1000 ||
          !c.timeoutS || c.timeoutS > kMaxRunMs / 1000) return BadArgs;
      return None;
    case Trigger:
      if (!channelFromId(c.motorId) || (c.flags & ~uint16_t(1))) return BadArgs;
      // fall through
    case Rinse:
      return (!c.durationX10 || c.durationX10 > kMaxRunMs / 100) ? BadArgs : None;
    default: return InvalidCommand;
  }
}

Error Controller::execute(const Command& c) {
  // ABORT must not service a due pending start first, even for a single pulse.
  if (c.opcode == Abort) {
    checkInputs();
    latch(Aborted);
    return fault_;  // Report the latched error immediately, including any earlier fault.
  }
  // Check faults and deadlines first. A command at the qualification boundary
  // must not briefly enable startup HIGH before it takes control.
  tick(!startup_);
  const Error invalid = validate(c);
  if (startup_) {
    // Hand HIGH straight to a timed HIGH run without pulsing the relay LOW.
    if (invalid == None && (c.opcode == Rinse || (c.opcode == Trigger && c.flags == 1)))
      startup_ = false;
    else
      cancelStartup();
  }
  if (invalid != None) return invalid;
  if (c.opcode == Status) return fault_;
  if (c.opcode == Clear) {
    if (busy()) return Busy;  // CLEAR is not a substitute for ABORT.
    if (!healthy_) return fault_;
    if (hw_.nowMs() - healthySince_ < kHealthyBeforeClearMs) return NotReady;
    hw_.outputsOff();
    fault_ = None;
    phase_ = Phase::Idle;
    channel_ = scale_ = 0;
    weight_ = 0;
    started_ = false;
    elapsedMs_ = 0;
    return None;
  }
  if (fault_ != None) return fault_;
  if (busy()) return Busy;
  if (!commissioned_) return HardwareLocked;
  if (!healthy_ || hw_.nowMs() - healthySince_ < kHealthyBeforeClearMs) return NotReady;

  hw_.outputsOff();
  operation_ = c.opcode;
  channel_ = c.opcode == Rinse ? 23 : channelFromId(c.motorId);
  scale_ = c.opcode == Rinse ? 0 : (channel_ <= kSauceCount ? 2 : 1);
  weight_ = 0;
  zeros_ = 0;
  started_ = true;
  elapsedMs_ = 0;
  startedAt_ = phaseAt_ = hw_.nowMs();
  lastPoll_ = startedAt_;
  limitMs_ = c.opcode == Dispense ? uint32_t(c.timeoutS) * 1000 : uint32_t(c.durationX10) * 100;
  if (c.opcode == Dispense) {
    slowAt_ = (uint32_t(c.targetX10) * c.slowPctX10 + 500) / 1000;
    // Preserve the actual legacy viscosity curve (not its erroneous README):
    // offset = max(0, 0.25 - 0.005 * softPct) g, rounded to 0.1 g.
    const uint16_t offset = c.softPctX10 < 500 ? (500 - c.softPctX10 + 100) / 200 : 0;
    stopAt_ = c.targetX10 > offset ? c.targetX10 - offset : 1;
    phase_ = Phase::Taring;
    if (!hw_.armScale(scale_, c.targetX10)) { latch(ScaleFault); return fault_; }
    // A bounded I2C call may advance time or coincide with a physical fault.
    if (!checkInputs() || deadline()) return fault_;
  } else {
    switchRail(c.opcode == Rinse || (c.flags & 1));
  }
  return None;
}

bool Controller::deadline() {
  const uint32_t now = hw_.nowMs();
  if (operation_ == Dispense && now - startedAt_ >= limitMs_) {
    latch(Timeout);
    return true;
  }
  if (operation_ == Dispense &&
      ((phase_ == Phase::Taring && now - startedAt_ >= kTareDeadlineMs) ||
       (phase_ != Phase::Taring && now - lastPoll_ >= kScaleReadDeadlineMs))) {
    latch(ScaleFault);
    return true;
  }
  if (operation_ != Dispense) {
    if (phase_ != Phase::Running && now - startedAt_ >= kTimedStartDeadlineMs) {
      latch(Timeout);
      return true;
    }
    if (phase_ == Phase::Running && now - runAt_ >= limitMs_) {
      finish();
      return true;
    }
  }
  return false;
}

void Controller::switchRail(bool high, uint32_t motorOffMs) {
  hw_.outputsOff();
  desiredHigh_ = high;
  motorOffMs_ = motorOffMs;
  phase_ = Phase::DeadTime;
  phaseAt_ = hw_.nowMs();
}

void Controller::finish() {
  hw_.outputsOff();
  phaseAt_ = hw_.nowMs();
  elapsedMs_ = phaseAt_ - startedAt_;
  phase_ = Phase::Idle;
}

void Controller::tick(bool allowScaleIo) {
  checkInputs();
  if (startup_) {
    // Any unhealthy sample cancels startup permanently, so healthySince_ is
    // still the boot timestamp. Expiry also runs during serial transmission.
    const uint32_t age = hw_.nowMs() - healthySince_;
    if (age >= kManualHighEndMs) cancelStartup();
    else if (allowScaleIo && age >= kHealthyBeforeClearMs) selectRail(true);
    return;
  }
  // Return manual controls to LOW after a commanded HIGH run. Never override
  // the normal relay sequencing of a start or the 500 ms dispensing rest.
  if ((!busy() || phase_ == Phase::Taring) && railHigh_ &&
      hw_.nowMs() - phaseAt_ >= kMotorOffBeforeRelayMs) selectRail(false);
  if (!busy()) return;
  if (deadline()) return;
  // During RS-485 transmission service shutdowns, but defer I2C and starts.
  if (!allowScaleIo) return;
  uint32_t now = hw_.nowMs();

  if (operation_ == Dispense) {
    if (phase_ == Phase::Taring && now - startedAt_ >= kTareDeadlineMs) {
      latch(ScaleFault);
      return;
    }
    if (phase_ == Phase::Taring && now - startedAt_ < kTareMinimumMs) return;
    if (now - lastPoll_ >= kScalePollMs) {
      ScaleSample sample = {};
      const bool ok = hw_.readScale(scale_, sample);
      now = hw_.nowMs();
      lastPoll_ = now;
      if (!ok || sample.weightX10 > kMaxTargetX10) { latch(ScaleFault); return; }
      if (!checkInputs() || deadline()) return;
      weight_ = sample.weightX10;
      if (phase_ == Phase::Taring) {
        zeros_ = weight_ <= kTareToleranceX10 && weight_ < stopAt_ && !sample.hit ? zeros_ + 1 : 0;
        if (zeros_ >= kTareZeroSamples) switchRail(slowAt_ != 0);
        return;
      }
      // Check weight in EVERY post-tare phase, including relay dead time.
      if (phase_ != Phase::Finishing && (sample.hit || weight_ >= stopAt_)) {
        hw_.outputsOff();
        phase_ = Phase::Finishing;
        phaseAt_ = now;
      } else if (phase_ == Phase::Running && desiredHigh_ && weight_ >= slowAt_) {
        // Keep polling the scale and checking stops while the motor coasts.
        switchRail(false, kDispenseSlowdownRestMs);
      }
    }
  }

  now = hw_.nowMs();
  switch (phase_) {
    case Phase::DeadTime:
      if (now - phaseAt_ >= motorOffMs_) {
        selectRail(desiredHigh_);
        phase_ = Phase::RelaySettle;
        phaseAt_ = now;
      }
      break;
    case Phase::RelaySettle:
      if (now - phaseAt_ >= kRelaySettleMs) {
        // No start is possible after an I2C/input/deadline failure above.
        hw_.outputOn(channel_);
        phase_ = Phase::Running;
        runAt_ = now;
      }
      break;
    case Phase::Finishing:
      if (now - phaseAt_ >= kFinishSettleMs) finish();
      break;
    default: break;
  }
}

void Controller::result(Error commandError, uint16_t seq, uint16_t regs[11]) const {
  for (uint8_t i = 0; i < 11; ++i) regs[i] = 0;
  regs[0] = commandError == None ? 0 : 1;
  regs[1] = commandError;
  switch (fault_) {
    case MotorFault: regs[2] = 2; break;
    case LeakFault: regs[2] = 3; break;
    case ScaleFault: regs[2] = 4; break;
    case Timeout: regs[2] = 5; break;
    case Aborted: regs[2] = 6; break;
    default: regs[2] = busy() ? 1 : 0; break;
  }
  regs[3] = seq;
  regs[4] = weight_;
  const uint32_t elapsed = busy() ? hw_.nowMs() - startedAt_ : elapsedMs_;
  regs[5] = started_ ? static_cast<uint16_t>(elapsed / 100 > 65535 ? 65535 : elapsed / 100) : 0;
  regs[6] = scale_;
  regs[7] = static_cast<uint16_t>(phase_);
  regs[8] = channel_;
  regs[9] = kVersion;
  regs[10] = commissioned_ ? 1 : 0;
}
}  // namespace mbc2
