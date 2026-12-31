#pragma once

#include <stdint.h>

static constexpr uint8_t R79_DMS_ENABLE_CABIN_CAMERA_BIT_PURE = 43u;

enum R79DmsStockDispositionPure : uint8_t {
  R79_DMS_STOCK_NONE_PURE = 0,
  R79_DMS_STOCK_R79_OWNED_PURE = 1,
  R79_DMS_STOCK_DMS_ONLY_PURE = 2,
};

static inline bool driverMonitoringDisablePolicyActivePure(
    bool dmsEnabled, bool profileSupported, bool apStateValid, bool apActive) {
  return dmsEnabled && profileSupported && apStateValid && apActive;
}

static inline bool r79DmsApplyFinalOverlayPure(uint8_t data[8], bool active) {
  if (!data || !active || (data[0] & 0x07u) != 1u) return false;
  const bool changed = (data[5] & 0x08u) != 0u;  // bit43
  data[5] &= (uint8_t)~0x08u;
  return changed;
}

static inline R79DmsStockDispositionPure r79DmsStockDispositionPure(
    bool mux1, bool dmsActive, bool r79Claimed, bool r79WorkPending) {
  if (!mux1) return R79_DMS_STOCK_NONE_PURE;
  if (r79Claimed) return R79_DMS_STOCK_R79_OWNED_PURE;
  if (dmsActive && !r79WorkPending) return R79_DMS_STOCK_DMS_ONLY_PURE;
  return R79_DMS_STOCK_NONE_PURE;
}

static constexpr uint32_t R79_DMS_LAUNCH_DELAY_MS_PURE = 3000u;
static constexpr int32_t  R79_DMS_LAUNCH_MIN_SPEED_KPH_X100_PURE = 200;  // > 2.00 km/h
static constexpr uint32_t R79_DMS_SPEED_FRESH_MS_PURE = 1000u;

enum R79DmsGuardReasonPure : uint8_t {
  R79_DMS_GUARD_OFF_PURE = 0,
  R79_DMS_GUARD_WAIT_GEAR_D_PURE = 1,
  R79_DMS_GUARD_WAIT_SPEED_PURE = 2,
  R79_DMS_GUARD_WAIT_DELAY_PURE = 3,
  R79_DMS_GUARD_ACTIVE_PURE = 4,
  R79_DMS_GUARD_WAIT_BUS_PURE = 5,
};

struct R79DmsLaunchGuardStatePure {
  bool movingInDrive;
  uint32_t movingStartedMs;
  bool launchedInDrive;
};

struct R79DmsLaunchGuardDecisionPure {
  bool allowed;
  uint8_t reason;
  uint32_t remainingDelayMs;
};

static inline const char *r79DmsGuardReasonNamePure(uint8_t reason) {
  switch (reason) {
    case R79_DMS_GUARD_OFF_PURE: return "OFF";
    case R79_DMS_GUARD_WAIT_GEAR_D_PURE: return "WAIT_GEAR_D";
    case R79_DMS_GUARD_WAIT_SPEED_PURE: return "WAIT_SPEED";
    case R79_DMS_GUARD_WAIT_DELAY_PURE: return "WAIT_DELAY";
    case R79_DMS_GUARD_ACTIVE_PURE: return "ACTIVE";
    case R79_DMS_GUARD_WAIT_BUS_PURE: return "WAIT_BUS";
    default: return "OFF";
  }
}

static constexpr uint32_t R79_DMS_MAX_REVERSE_SKEW_MS_PURE = 50u;

static inline uint32_t r79DmsElapsedClampedPure(uint32_t nowMs, uint32_t sinceMs) {
  const uint32_t delta = nowMs - sinceMs;
  if (delta <= 0x7FFFFFFFu) return delta;
  const uint32_t reverseSkew = sinceMs - nowMs;
  return reverseSkew <= R79_DMS_MAX_REVERSE_SKEW_MS_PURE ? 0u : delta;
}

static inline bool r79DmsTimestampFreshPure(
    uint32_t nowMs, uint32_t observedMs, uint32_t timeoutMs) {
  if (observedMs == 0u) return false;
  return r79DmsElapsedClampedPure(nowMs, observedMs) <= timeoutMs;
}

static inline void r79DmsLaunchGuardResetPure(R79DmsLaunchGuardStatePure &state) {
  state.movingInDrive = false;
  state.movingStartedMs = 0u;
  state.launchedInDrive = false;
}

static inline void r79DmsLaunchGuardObserveApPure(
    R79DmsLaunchGuardStatePure &state, bool apStateValid, bool apActive, uint32_t /*nowMs*/) {
  if (!apStateValid || !apActive) {
    r79DmsLaunchGuardResetPure(state);
  }
}

static inline void r79DmsLaunchGuardObserveGearPure(
    R79DmsLaunchGuardStatePure &state, bool gearValid, uint8_t gearRaw,
    uint8_t driveGearValue = 4u) {
  if (!gearValid || gearRaw != driveGearValue) {
    r79DmsLaunchGuardResetPure(state);
  }
}

static inline void r79DmsLaunchGuardObserveSpeedPure(
    R79DmsLaunchGuardStatePure &state, bool requireSpeed,
    bool speedValid, int32_t speedKphX100,
    int32_t minSpeedKphX100 = R79_DMS_LAUNCH_MIN_SPEED_KPH_X100_PURE) {
  if (!state.launchedInDrive && requireSpeed &&
      (!speedValid || speedKphX100 <= minSpeedKphX100)) {
    state.movingInDrive = false;
    state.movingStartedMs = 0u;
  }
}

// Park-start launch guard for DMS bit43 (UI_enableCabinCamera = 0).
// Fail-closed:
//  - Never transmits 0x3FD unless FSD/AP is active AND gear is confirmed D
//    (P/R/N or stale gear immediately disarms, protecting Park-start, reverse-out,
//    and destination Autopark).
//  - Settle timer starts ONLY after D gear AND forward speed > minSpeedKphX100
//    hold simultaneously, so waiting in Park or standstill never burns down the timer.
//  - Elapsed duration is clamped against minor cross-core clock skew (nowMs < sinceMs
//    yields 0 ms, never unsigned underflow).
//  - Once continuously moving forward in D (> minSpeedKphX100) for >= launchDelayMs,
//    latches for the rest of the D-gear FSD/AP session (stays active at red lights in D),
//    and immediately resets on FSD/AP exit, shifting to P/R/N, DMS off, or CAN recovery.
static inline R79DmsLaunchGuardDecisionPure r79DmsLaunchGuardStepPure(
    R79DmsLaunchGuardStatePure &state,
    bool dmsEnabled, bool profileSupported,
    bool apStateValid, bool apActive,
    bool gearValid, uint8_t gearRaw,
    bool requireSpeed, bool speedFreshValid, int32_t speedKphX100,
    uint32_t nowMs,
    uint8_t driveGearValue = 4u,
    uint32_t launchDelayMs = R79_DMS_LAUNCH_DELAY_MS_PURE,
    int32_t minSpeedKphX100 = R79_DMS_LAUNCH_MIN_SPEED_KPH_X100_PURE) {
  if (!driverMonitoringDisablePolicyActivePure(
          dmsEnabled, profileSupported, apStateValid, apActive)) {
    r79DmsLaunchGuardResetPure(state);
    return {false, R79_DMS_GUARD_OFF_PURE, 0u};
  }

  if (!gearValid || gearRaw != driveGearValue) {
    r79DmsLaunchGuardResetPure(state);
    return {false, R79_DMS_GUARD_WAIT_GEAR_D_PURE, 0u};
  }

  if (state.launchedInDrive) {
    return {true, R79_DMS_GUARD_ACTIVE_PURE, 0u};
  }

  if (requireSpeed && (!speedFreshValid || speedKphX100 <= minSpeedKphX100)) {
    state.movingInDrive = false;
    state.movingStartedMs = 0u;
    return {false, R79_DMS_GUARD_WAIT_SPEED_PURE, 0u};
  }

  if (!state.movingInDrive) {
    state.movingInDrive = true;
    state.movingStartedMs = nowMs ? nowMs : 1u;
  }

  const uint32_t elapsedMs = r79DmsElapsedClampedPure(nowMs, state.movingStartedMs);
  if (elapsedMs < launchDelayMs) {
    return {false, R79_DMS_GUARD_WAIT_DELAY_PURE, launchDelayMs - elapsedMs};
  }

  state.launchedInDrive = true;
  return {true, R79_DMS_GUARD_ACTIVE_PURE, 0u};
}

// Side-effect-free read-only evaluation for HTTP GET / snapshot telemetry.
// Never mutates the live CAN-owned guard state.
static inline R79DmsLaunchGuardDecisionPure r79DmsLaunchGuardPeekPure(
    const R79DmsLaunchGuardStatePure &state,
    bool dmsEnabled, bool profileSupported,
    bool apStateValid, bool apActive,
    bool gearValid, uint8_t gearRaw,
    bool requireSpeed, bool speedFreshValid, int32_t speedKphX100,
    uint32_t nowMs,
    uint8_t driveGearValue = 4u,
    uint32_t launchDelayMs = R79_DMS_LAUNCH_DELAY_MS_PURE,
    int32_t minSpeedKphX100 = R79_DMS_LAUNCH_MIN_SPEED_KPH_X100_PURE) {
  R79DmsLaunchGuardStatePure copy = state;
  return r79DmsLaunchGuardStepPure(
      copy, dmsEnabled, profileSupported, apStateValid, apActive,
      gearValid, gearRaw, requireSpeed, speedFreshValid, speedKphX100,
      nowMs, driveGearValue, launchDelayMs, minSpeedKphX100);
}
