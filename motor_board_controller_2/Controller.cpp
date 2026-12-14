#include "Controller.h"

namespace mbc2 {
constexpr uint16_t kBeepGapMs = 150;
constexpr uint16_t kAlarmRepeatMs = 10000;

void Buzzer::drive(bool high) {
  if (high_ == high) return;
  hw_.setBuzzer(high);
  high_ = high;
}

void Buzzer::stop() {
  drive(false);
  count_ = 0;
  repeat_ = None;
  waitGap_ = false;
}

void Buzzer::play(uint8_t count, Pulse pulse, Error repeat) {
  // Separate a replacement pattern from a pulse already sounding.
  waitGap_ = high_;
  count_ = count;
  pulse_ = pulse;
  repeat_ = repeat;
  startedAt_ = hw_.nowMs();
  drive(!waitGap_);
}

void Buzzer::service() {
  if (!active()) return;
  const uint32_t now = hw_.nowMs();
  uint32_t elapsed = now - startedAt_;
  if (waitGap_) {
    if (elapsed < kBeepGapMs) return;
    waitGap_ = false;
    startedAt_ = now;
    elapsed = 0;
  }
  if (repeat_ != None && elapsed >= kAlarmRepeatMs) {
    startedAt_ = now;  // No catch-up bursts after a delayed loop.
    elapsed = 0;
  }
  const uint16_t period = pulse_ + kBeepGapMs;
  if (elapsed >= uint32_t(count_) * period - kBeepGapMs) {
    if (repeat_ == None) stop();
    else drive(false);
    return;
  }
  drive(uint16_t(elapsed) % period < pulse_);
}

void Buzzer::alarm(Error error) {
  // A live leak takes audible priority over a motor fault. Neither is
  // silenced or restarted by polling, another abort or a failed clear.
  if (repeat_ == LeakFault || (repeat_ == MotorFault && error != LeakFault)) return;
  switch (error) {
    case LeakFault:  play(3, Long, LeakFault); break;
    case MotorFault: play(5, Short, MotorFault); break;
    case Aborted:    play(2, Long); break;
    case ScaleFault:
    case OverLoad:   play(3, Short); break;
    case Timeout:    play(4, Short); break;
    default:         stop(); break;
  }
}

void Controller::enableEvents(bool enabled) {
  eventsEnabled_ = enabled;
  if (!enabled) {
    eventHead_ = eventCount_ = 0;
    eventsMissed_ = false;
  }
  // A command reply takes priority over pending notices. Mark the older
  // transitions so a delayed RUNNING line after abort cannot look like a restart.
  earlierCount_ = eventCount_;
}

void Controller::report(EventKind kind, Error error, uint16_t opcode) {
  if (!eventsEnabled_) return;
  if (eventCount_ == kEventCount) {
    // Keep the most recent transitions. Never wait on the USB reader.
    eventsMissed_ = true;
    eventHead_ = (eventHead_ + 1) % kEventCount;
    if (earlierCount_) --earlierCount_;
    --eventCount_;
  }
  Event& e = events_[(eventHead_ + eventCount_) % kEventCount];
  ++eventCount_;
  e.kind = kind;
  e.inputs = confirmedInputs_;
  e.high = railHigh_;
  e.earlier = e.missed = false;
  e.error = error;
  e.issue = scaleIssue_;
  e.opcode = opcode;
  // An unrelated idle fault must not inherit the previous motor or weight.
  e.channel = busy() ? channel_ : 0;
  e.weightX10 = e.channel && hasWeight() ? weight_ : UINT16_MAX;
  e.elapsedX10 = e.channel ? (hw_.nowMs() - startedAt_) / 100 : 0;
}

bool Controller::nextEvent(Event& event) {
  if (!eventCount_) return false;
  event = events_[eventHead_];
  event.earlier = earlierCount_ != 0;
  if (earlierCount_) --earlierCount_;
  event.missed = eventsMissed_;
  eventsMissed_ = false;
  eventHead_ = (eventHead_ + 1) % kEventCount;
  --eventCount_;
  return true;
}

void Controller::begin() {
  enableEvents(false);
  confirmedInputs_ = 0;
  hw_.outputsOff();
  buzzer_.stop();
  phase_ = Phase::Idle;
  fault_ = None;
  healthy_ = qualified_ = false;
  started_ = runStarted_ = haveSample_ = scaleArmed_ = extraLow_ = false;
  tareAcknowledged_ = false;
  scaleIssue_ = ScaleIssue::None;
  orphanDose_[0] = orphanDose_[1] = false;
  channel_ = scale_ = 0;
  operation_ = weight_ = 0;
  elapsedMs_ = 0;
  // setup() already set all outputs LOW. Every reset starts a new session.
  // Only the next transaction ID survives. Never resume a command.
  railHigh_ = false;
  nextId_ = hw_.restoreNextId();
  lastModbusId_ = 0;
  motorFault_ = leak1_ = leak2_ = FaultTimer{};
  bootAt_ = hw_.nowMs();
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
  const bool manual = startup_;
  cancelStartup();
  hw_.outputsOff();
  // Repeated fault samples must not restart the relay release timer.
  if (busy()) {
    phaseAt_ = hw_.nowMs();
    elapsedMs_ = phaseAt_ - startedAt_;
  }
  if (fault_ == None) {
    fault_ = error;  // Preserve the first fault for status and clear.
    buzzer_.alarm(error);
    // Abort already has an immediate USB reply or a Modbus command event.
    if (error != Aborted) report(manual ? EventKind::StartupFault : EventKind::Fault, error);
  } else if (error == MotorFault || error == LeakFault) {
    buzzer_.alarm(error);
  }
  phase_ = Phase::Fault;
}

bool Controller::FaultTimer::update(bool asserted, uint32_t now, uint32_t debounceMs) {
  if (asserted && !timing) since = now;
  timing = asserted;
  return timing && now - since >= debounceMs;
}

bool Controller::checkInputs() {
  const Inputs input = hw_.inputs();
  const uint32_t now = hw_.nowMs();
  // Always sample all three. Alternating wet probes cannot share elapsed time.
  const bool motor = motorFault_.update(input.motorFault, now, kMotorFaultDebounceMs);
  const bool leak1 = leak1_.update(input.leak1, now, kLeakDebounceMs);
  const bool leak2 = leak2_.update(input.leak2, now, kLeakDebounceMs);
  const uint8_t confirmed = (motor ? MotorInput : 0) | (leak1 ? Leak1Input : 0) |
                            (leak2 ? Leak2Input : 0);
  if (confirmed != confirmedInputs_) {
    confirmedInputs_ = confirmed;
    // A subsequent leak can change the alarm while the first fault stays
    // latched. Report each change, not each sample or repeated buzzer cycle.
    if (fault_ != None) report(EventKind::Inputs, fault_);
  }
  if (input.motorFault || input.leak1 || input.leak2) {
    // A pending input blocks new enables and clear immediately. Keep servicing
    // any existing operation and its deadlines until a fault is confirmed.
    healthy_ = qualified_ = false;
    if (!motor && !leak1 && !leak2) return true;
    latch(leak1 || leak2 ? LeakFault : MotorFault);
    return false;
  }
  if (!healthy_) {
    healthy_ = true;
    healthySince_ = now;
  }
  if (!qualified_ && now - healthySince_ >= kHealthyBeforeClearMs)
    qualified_ = true;
  return true;
}

Error Controller::validate(const Command& c) {
  switch (c.opcode) {
    case Status: case Clear: case Abort: return None;
    case Dispense:
      if (!channelFromId(c.motorId) || !c.targetX10 || c.targetX10 > kMaxTargetX10 ||
          c.slowPctX10 > 1000 || c.softPctX10 > 1000 ||
          c.timeoutX10 < 10 || c.timeoutX10 > kMaxRunMs / 100) return BadArgs;
      return None;
    case Trigger:
      if (!channelFromId(c.motorId) || (c.flags & ~uint16_t(1))) return BadArgs;
      // fall through
    case Rinse:
      return (!c.durationX10 || c.durationX10 > kMaxRunMs / 100) ? BadArgs : None;
    default: return InvalidCommand;
  }
}

Error Controller::testBeep() {
  tick(false);
  if (fault_ != None) return fault_;
  if (busy() || buzzer_.active()) return Busy;
  buzzer_.play(1, Buzzer::Short);
  return None;
}

void Controller::scaleStatus(ScaleState (&states)[2]) {
  states[0] = states[1] = ScaleState::Unchecked;
  if (busy() || scaleArmed_) {
    // Only the regular dose poll may read a scale during an operation.
    if (busy() && operation_ == Dispense) {
      states[scale_ - 1] = !tareAcknowledged_ ? ScaleState::Waiting :
                           !haveSample_ ? ScaleState::Taring : ScaleState::Ready;
    }
    return;
  }
  // One read per address, never an arm, tare, cancellation or fault clear.
  for (uint8_t i = 0; i < 2; ++i) {
    // A Nano treats reads as a keepalive. If a prior dose survived a Mega
    // reset, allow its 1 s expiry even under continuous USB status polling.
    if (orphanDose_[i] && hw_.nowMs() - orphanSeenAt_[i] < 1200) continue;
    orphanDose_[i] = false;
    ScaleSample sample = {};
    states[i] = hw_.readScale(i + 1, sample);
    if (states[i] != ScaleState::Online) continue;
    if (sample.dose) {
      orphanDose_[i] = true;
      orphanSeenAt_[i] = hw_.nowMs();
    }
    if (sample.flags & scale_v2::Failure) states[i] = ScaleState::SensorFault;
    else if (sample.dose) states[i] = ScaleState::InUse;
  }
}

Error Controller::execute(const Command& c, bool modbus) {
  const Error result = executeCommand(c, modbus);
  if (modbus && c.opcode != Status) report(EventKind::Modbus, result, c.opcode);
  if (c.opcode == Dispense && result == None) report(EventKind::Taring);
  return result;
}

Error Controller::executeCommand(const Command& c, bool modbus) {
  // ABORT must not service a due pending start first, even for a single pulse.
  if (c.opcode == Abort) {
    checkInputs();
    latch(Aborted);
    return fault_;  // Report the latched error immediately, including any earlier fault.
  }
  // Check faults and deadlines first. A command at the qualification boundary
  // must not briefly enable startup HIGH before it takes control.
  tick(false);  // A status request must never advance a pending output start.
  const Error invalid = validate(c);
  if (invalid != None) return invalid;
  // USB diagnostics and automatic Modbus polls are read-only.
  if (c.opcode == Status) return fault_;
  if (c.opcode == Clear) {
    if (startup_) buzzer_.stop();
    cancelStartup();
    if (busy()) return Busy;  // CLEAR is not a substitute for ABORT.
    if (!healthy_ && fault_ != None) return fault_;
    if (!qualified_) return NotReady;
    hw_.outputsOff();
    releaseScale();
    if (fault_ == Interrupted && !hw_.saveNextId(nextId_)) return Interrupted;
    lastModbusId_ = 0;
    if (fault_ != None) buzzer_.play(2, Buzzer::Short);
    fault_ = None;
    scaleIssue_ = ScaleIssue::None;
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
  if (!qualified_) return NotReady;
  if (modbus && c.seq != nextId_) return SequenceError;

  buzzer_.stop();  // Keep the Mega quiet through tare, operation and settling.
  // Keep manual HIGH through validation of a HIGH start. A failed write or
  // new fault can still drop it immediately because no motor has started.
  if (c.opcode != Rinse && !(c.opcode == Trigger && c.flags == 1))
    cancelStartup();
  hw_.outputsOff();
  releaseScale();
  const uint32_t acceptedAt = hw_.nowMs();
  dose_ = nextId_;
  nextId_ = dose_ == 65535 ? 1 : dose_ + 1;
  lastModbusId_ = modbus ? dose_ : 0;
  // An interrupted write cannot leave a motor running. Recheck physical inputs
  // after committing the transaction and before any further action.
  if (!hw_.saveNextId(nextId_)) { latch(Interrupted); return fault_; }
  if (!checkInputs()) return fault_;
  startup_ = false;  // A HIGH run takes over without pulsing the relay LOW.
  operation_ = c.opcode;
  channel_ = c.opcode == Rinse ? 23 : channelFromId(c.motorId);
  scale_ = c.opcode == Rinse ? 0 : (channel_ <= kSauceCount ? 2 : 1);
  weight_ = 0;
  zeros_ = 0;
  started_ = true;
  runStarted_ = extraLow_ = false;
  elapsedMs_ = 0;
  startedAt_ = acceptedAt;
  lastPoll_ = phaseAt_ = hw_.nowMs();
  limitMs_ = uint32_t(c.opcode == Dispense ? c.timeoutX10 : c.durationX10) * 100;
  if (c.opcode == Dispense) {
    slowAt_ = (uint32_t(c.targetX10) * c.slowPctX10 + 500) / 1000;
    // Preserve the actual legacy viscosity curve (not its erroneous README):
    // offset = max(0, 0.25 - 0.005 * softPct) g, rounded to 0.1 g.
    const uint16_t offset = c.softPctX10 < 500 ? (500 - c.softPctX10 + 100) / 200 : 0;
    stopAt_ = c.targetX10 > offset ? c.targetX10 - offset : 1;
    phase_ = Phase::Taring;
    orphanDose_[scale_ - 1] = false;
    tareAcknowledged_ = false;
    haveSample_ = false;
    scaleArmed_ = true;
    if (!hw_.armScale(scale_, dose_, c.targetX10)) {
      failScale(ScaleIssue::TareRequest);
      return fault_;
    }
    // A bounded I2C call may advance time or coincide with a physical fault.
    if (!checkInputs() || deadline()) return fault_;
  } else {
    switchRail(c.opcode == Rinse || (c.flags & 1));
  }
  return None;
}

bool Controller::deadline() {
  const uint32_t now = hw_.nowMs();
  // Once cutoff has stopped the pump, finish settling even across a deadline.
  // All feedback and physical fault checks still apply during settling.
  if (operation_ == Dispense && phase_ != Phase::Finishing && now - startedAt_ >= limitMs_) {
    if (!runStarted_ || !qualified_ || extraLow_) {
      latch(Timeout);
      return true;
    }
    extraLow_ = true;
    // Keep the original tare, cutoff, dose ID and elapsed clock. An existing
    // slowdown keeps its remaining rest. A running LOW motor stays on.
    if (desiredHigh_) switchRail(false, kDispenseSlowdownRestMs);
    report(EventKind::Extension);
    // Bound the transition separately. Only actual LOW running uses the 3 s.
    limitMs_ += phase_ == Phase::Running ? kDispenseExtraLowMs : kTimedStartDeadlineMs;
  }
  if (operation_ == Dispense &&
      ((phase_ == Phase::Taring && now - startedAt_ >= kTareDeadlineMs) ||
       (phase_ != Phase::Taring && now - lastPoll_ >= kScaleReadDeadlineMs) ||
       (haveSample_ && now - lastFresh_ >= kSampleDeadlineMs))) {
    failScale(phase_ == Phase::Taring && now - startedAt_ >= kTareDeadlineMs ?
              ScaleIssue::TareTimeout : ScaleIssue::Stale);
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
  if (runStarted_) report(EventKind::Slowdown);
}

void Controller::finish() {
  hw_.outputsOff();
  phaseAt_ = hw_.nowMs();
  elapsedMs_ = phaseAt_ - startedAt_;
  report(EventKind::Complete);
  phase_ = Phase::Idle;
  buzzer_.play(1, Buzzer::Short);
}

void Controller::releaseScale() {
  if (!scaleArmed_) return;
  scaleArmed_ = false;
  hw_.cancelScale(scale_, dose_);  // Best effort. The Nano also expires its session.
}

bool Controller::failScale(ScaleIssue issue) {
  scaleIssue_ = issue;
  latch(ScaleFault);
  return false;
}

bool Controller::pollScale(bool& fresh) {
  ScaleSample sample = {};
  const ScaleState reply = hw_.readScale(scale_, sample);
  // A reply that *finishes* late must not renew either deadline.
  if (!checkInputs() || deadline()) return false;
  if (reply == ScaleState::NoReply) return failScale(ScaleIssue::NoReply);
  if (reply == ScaleState::InvalidReply) return failScale(ScaleIssue::InvalidReply);
  if (reply == ScaleState::BusTimeout) return failScale(ScaleIssue::BusTimeout);
  if (reply != ScaleState::Online) return failScale(ScaleIssue::Read);
  if (sample.dose != dose_) return failScale(ScaleIssue::DoseMismatch);
  if (sample.weightX10 > kMaxTargetX10) return failScale(ScaleIssue::Measurement);
  tareAcknowledged_ = true;
  lastPoll_ = hw_.nowMs();
  if (sample.flags == 0 && phase_ == Phase::Taring && !haveSample_) return true;
  if (sample.flags & scale_v2::Failure) return failScale(ScaleIssue::SensorFailure);
  // Older v2 Nanos already clamp negative weights to zero, but keep Under
  // set for the entire dose. Later positive weights and Hit are still valid.
  if ((sample.flags & ~(scale_v2::Hit | scale_v2::Under | scale_v2::Over)) != scale_v2::Valid)
    return failScale(ScaleIssue::Measurement);
  const uint16_t delta = sample.number - sampleNo_;
  if (haveSample_ && delta == 0) {
    if (sample.weightX10 != weight_ || sample.flags != sampleFlags_)
      return failScale(ScaleIssue::Measurement);
    return true;
  }
  if (haveSample_ && delta >= 0x8000) return failScale(ScaleIssue::Stale);
  // The Nano caps the number at 999.0 g and retains Over for the dose.
  // Check it before Hit so a clipped reading cannot complete a dispense.
  if (sample.flags & scale_v2::Over) {
    latch(OverLoad);
    return false;
  }
  const bool firstSample = !haveSample_;
  haveSample_ = fresh = true;
  sampleNo_ = sample.number;
  sampleFlags_ = sample.flags;
  lastFresh_ = lastPoll_;
  weight_ = sample.weightX10;
  const bool hit = (sample.flags & scale_v2::Hit) || weight_ >= stopAt_;
  if (!runStarted_) {
    if (hit) return failScale(ScaleIssue::PreStartCutoff);
    if (weight_ > kTareToleranceX10) {
      // Discard a pending start, even on the last relay-settling sample.
      // Keep the same tare, dose ID, freshness checks and original deadlines.
      zeros_ = 0;
      if (firstSample || phase_ != Phase::Taring) report(EventKind::ZeroRetry);
      if (phase_ != Phase::Taring) {
        phase_ = Phase::Taring;
        phaseAt_ = lastPoll_;
      }
    } else if (phase_ == Phase::Taring && ++zeros_ >= kTareZeroSamples) {
      switchRail(slowAt_ != 0);
      report(EventKind::TareReady);
    }
  } else if (phase_ != Phase::Finishing && hit) {
    hw_.outputsOff();
    phase_ = Phase::Finishing;
    phaseAt_ = hw_.nowMs();
    report(EventKind::Cutoff);
  } else if (phase_ == Phase::Running && desiredHigh_ && weight_ >= slowAt_) {
    switchRail(false, kDispenseSlowdownRestMs);
  }
  return true;
}

void Controller::tick(bool allowScaleIo) {
  checkInputs();
  buzzer_.service();  // Also runs while the RS-485 transmitter is draining.
  if (startup_) {
    // Input chatter must never extend the 20 s window or reopen it later.
    const uint32_t age = hw_.nowMs() - bootAt_;
    if (age >= kManualHighEndMs) {
      const bool wasHigh = railHigh_;
      cancelStartup();
      if (wasHigh) {
        buzzer_.play(1, Buzzer::Long);
        report(EventKind::ManualSpeed);
      }
    } else if (allowScaleIo && !railHigh_ && qualified_) {
      selectRail(true);
      buzzer_.play(2, Buzzer::Short);
      report(EventKind::ManualSpeed);
    }
    return;
  }
  // Return manual controls to LOW after a commanded HIGH run. Never override
  // the normal relay sequencing of a start or the 500 ms dispensing rest.
  if ((!busy() || phase_ == Phase::Taring) && railHigh_ &&
      hw_.nowMs() - phaseAt_ >= kMotorOffBeforeRelayMs) {
    selectRail(false);
    if (!busy()) report(EventKind::Standby);
  }
  if (!busy() || deadline()) {
    if (allowScaleIo) releaseScale();
    return;
  }
  // During RS-485 transmission service shutdowns, but defer I2C and starts.
  if (!allowScaleIo) return;
  uint32_t now = hw_.nowMs();

  bool fresh = false;
  if (operation_ == Dispense && now - lastPoll_ >= kScalePollMs) {
    if (!pollScale(fresh)) return;
  }

  now = hw_.nowMs();
  switch (phase_) {
    case Phase::DeadTime:
      if (desiredHigh_ && !qualified_) return;
      if (now - phaseAt_ >= motorOffMs_) {
        selectRail(desiredHigh_);
        phase_ = Phase::RelaySettle;
        phaseAt_ = now;
        report(EventKind::Relay);
      }
      break;
    case Phase::RelaySettle:
      if (qualified_ && now - phaseAt_ >= kRelaySettleMs) {
        // Initial start and LOW restart both require a new filtered sample
        // at or after relay settling. Cached replies never authorize motion.
        if (operation_ == Dispense && !fresh) return;
        runStarted_ = true;
        hw_.outputOn(channel_);
        phase_ = Phase::Running;
        runAt_ = now;
        if (extraLow_) limitMs_ = now - startedAt_ + kDispenseExtraLowMs;
        report(EventKind::Running);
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
    case LinkFault: regs[2] = 8; break;
    case Interrupted: regs[2] = 9; break;
    case OverLoad: regs[2] = 10; break;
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
