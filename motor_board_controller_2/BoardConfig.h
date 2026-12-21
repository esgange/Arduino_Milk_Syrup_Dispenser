#pragma once
#include <stdint.h>

namespace mbc2 {
// Motor commands enabled at the user's request for supervised testing.
// This software permission is NOT a declaration of electrical qualification.
// Set false to restore the communications-only commissioning lock.
constexpr bool kHardwareCommissioned = true;
// Legacy assumption, NOT a substitute for measuring the relay's NC/NO wiring.
constexpr bool kHighRailRelayLevel = true;
constexpr uint8_t kMotorPins[22] = {
    2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12,
    25, 27, 29, 31, 33, 35, 37, 39, 41, 43, 45};
constexpr uint8_t kSauceCount = 15;
constexpr uint8_t kMilkCount = 7;
static_assert(kSauceCount + kMilkCount == sizeof(kMotorPins) / sizeof(kMotorPins[0]),
              "Each motor channel must have one ingredient");
constexpr uint8_t kRinserPin = 49;
constexpr uint8_t kRelayPin = 23;
constexpr uint8_t kFaultPin = 51;
constexpr uint8_t kRs485DirectionPin = 17;
constexpr uint8_t kStatusPin = 13;
constexpr uint8_t kSlaveId = 1;
constexpr uint32_t kBaud = 19200;
constexpr uint8_t kScaleAddresses[2] = {0x2A, 0x2B};
// Sauce1..3 dispense over the Milk scale. Motor names, pins and IDs stay unchanged.
// Scale IDs also appear in USB status and Modbus register 0x0106.
inline uint8_t scaleForChannel(uint8_t ch) {
  if (ch == 0 || ch > kSauceCount + kMilkCount) return 0;
  return ch <= 3 || ch > kSauceCount ? 1 : 2;  // 1 = Milk, 2 = Sauce
}

// Conservative starting values; verify coast/discharge time on the real load.
constexpr uint32_t kMotorOffBeforeRelayMs = 100;
constexpr uint32_t kDispenseSlowdownRestMs = 500;  // HIGH to LOW only, before relay selection.
static_assert(kDispenseSlowdownRestMs >= kMotorOffBeforeRelayMs,
              "Dispense rest must cover the minimum motor-off interval");
constexpr uint32_t kRelaySettleMs = 50;
// A delayed trigger/rinse must not hold the manual rail HIGH indefinitely.
constexpr uint32_t kTimedStartDeadlineMs = 1000;
constexpr uint32_t kDispenseExtraLowMs = 3000;  // Once per dose, counted while running LOW.
static_assert(kDispenseSlowdownRestMs + kRelaySettleMs < kTimedStartDeadlineMs,
              "Timeout slowdown must leave time for a fresh sample");
static_assert(kMotorOffBeforeRelayMs + kRelaySettleMs < kTimedStartDeadlineMs,
              "Timed starts need time for relay sequencing");
constexpr uint32_t kMotorFaultDebounceMs = 1000;
constexpr uint32_t kLeakDebounceMs = 3000;  // Each sensor has an independent timer.
constexpr uint32_t kHealthyBeforeClearMs = 500;
// D23 only. The manual motor buttons drive the enables independently of the Mega.
constexpr uint32_t kManualHighEndMs = 20000;
static_assert(kHealthyBeforeClearMs >= kMotorOffBeforeRelayMs &&
              kHealthyBeforeClearMs < kManualHighEndMs, "Invalid startup relay timing");
constexpr uint32_t kScalePollMs = 50;
constexpr uint32_t kScaleReadDeadlineMs = 250;
constexpr uint32_t kTareDeadlineMs = 5000;
constexpr uint16_t kTareToleranceX10 = 5;  // Accept up to 0.5 g before the first start only.
constexpr uint8_t kTareZeroSamples = 3;
constexpr uint32_t kFinishSettleMs = 500;
constexpr uint32_t kMaxRunMs = 600000;
constexpr uint16_t kMaxTargetX10 = 9990;
constexpr uint16_t kVersion = 0x0300;
constexpr uint32_t kUsbLineDeadlineMs = 2000;
constexpr uint32_t kTransmitDeadlineMs = 50;
constexpr uint32_t kSampleDeadlineMs = 250;

// Channels 1..15 are Sauce, 16..22 are Milk. Only Rinse selects channel 23.
constexpr uint8_t kSauceIdBase = 20;  // Sauce1 = 21
constexpr uint8_t kMilkIdBase = 10;   // Milk1 = 11
inline uint8_t channelFromId(uint16_t id) {
  if (id > kSauceIdBase && id <= kSauceIdBase + kSauceCount)
    return id - kSauceIdBase;
  if (id > kMilkIdBase && id <= kMilkIdBase + kMilkCount)
    return kSauceCount + (id - kMilkIdBase);
  return 0;
}
inline uint16_t idFromChannel(uint8_t ch) {
  if (ch >= 1 && ch <= kSauceCount) return kSauceIdBase + ch;
  if (ch > kSauceCount && ch <= kSauceCount + kMilkCount)
    return kMilkIdBase + (ch - kSauceCount);
  return 0;
}
}  // namespace mbc2
