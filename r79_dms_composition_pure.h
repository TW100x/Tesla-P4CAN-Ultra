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
  R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE = 1,
  R79_DMS_GUARD_WAIT_SPEED_PURE = 2,
  R79_DMS_GUARD_WAIT_DELAY_PURE = 3,
  R79_DMS_GUARD_ACTIVE_PURE = 4,
};

struct R79DmsLaunchGuardStatePure {
  bool apSessionActive;
  uint32_t apEnteredMs;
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
    case R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE: return "WAIT_DRIVE_GEAR";
    case R79_DMS_GUARD_WAIT_SPEED_PURE: return "WAIT_SPEED";
    case R79_DMS_GUARD_WAIT_DELAY_PURE: return "WAIT_DELAY";
    case R79_DMS_GUARD_ACTIVE_PURE: return "ACTIVE";
    default: return "OFF";
  }
}

static inline bool r79DmsGearIsDrivingPure(
    bool gearValid, uint8_t gearRaw,
    uint8_t driveGearValue = 4u, uint8_t reverseGearValue = 2u) {
  return gearValid && (gearRaw == driveGearValue || gearRaw == reverseGearValue);
}

static inline int32_t r79DmsAbsSpeedKphX100Pure(int32_t speedKphX100) {
  return speedKphX100 < 0 ? -speedKphX100 : speedKphX100;
}

static inline void r79DmsLaunchGuardResetPure(R79DmsLaunchGuardStatePure &state) {
  state.apSessionActive = false;
  state.apEnteredMs = 0u;
  state.launchedInDrive = false;
}

static inline void r79DmsLaunchGuardObserveApPure(
    R79DmsLaunchGuardStatePure &state, bool apStateValid, bool apActive, uint32_t nowMs) {
  if (!apStateValid || !apActive) {
    r79DmsLaunchGuardResetPure(state);
    return;
  }
  if (!state.apSessionActive) {
    state.apSessionActive = true;
    state.apEnteredMs = nowMs;
    state.launchedInDrive = false;
  }
}

static inline void r79DmsLaunchGuardObserveGearPure(
    R79DmsLaunchGuardStatePure &state, bool gearValid, uint8_t gearRaw,
    uint8_t driveGearValue = 4u, uint8_t reverseGearValue = 2u) {
  if (!r79DmsGearIsDrivingPure(gearValid, gearRaw, driveGearValue, reverseGearValue)) {
    state.launchedInDrive = false;
  }
}

// Park-start launch guard for DMS bit43 (UI_enableCabinCamera = 0).
// Fail-closed: never transmits 0x3FD while in P/N, while gear/speed is stale,
// while |speed| <= minSpeedKphX100 (0x257 speed is signed negative in Reverse),
// or during the first launchDelayMs of FSD/AP. Once launched in a driving gear
// (D or R, |speed| > minSpeedKphX100, >= launchDelayMs), stays latched across
// mid-drive red-light stops and autonomous FSD 3-point U-turns (D <-> R) until
// FSD/AP exits, gear shifts to P/N, DMS is turned off, or CAN recovery runs.
static inline R79DmsLaunchGuardDecisionPure r79DmsLaunchGuardStepPure(
    R79DmsLaunchGuardStatePure &state,
    bool dmsEnabled, bool profileSupported,
    bool apStateValid, bool apActive,
    bool gearValid, uint8_t gearRaw,
    bool requireSpeed, bool speedFreshValid, int32_t speedKphX100,
    uint32_t nowMs,
    uint8_t driveGearValue = 4u,
    uint32_t launchDelayMs = R79_DMS_LAUNCH_DELAY_MS_PURE,
    int32_t minSpeedKphX100 = R79_DMS_LAUNCH_MIN_SPEED_KPH_X100_PURE,
    uint8_t reverseGearValue = 2u) {
  if (!driverMonitoringDisablePolicyActivePure(
          dmsEnabled, profileSupported, apStateValid, apActive)) {
    r79DmsLaunchGuardResetPure(state);
    return {false, R79_DMS_GUARD_OFF_PURE, 0u};
  }

  if (!state.apSessionActive) {
    state.apSessionActive = true;
    state.apEnteredMs = nowMs;
    state.launchedInDrive = false;
  }

  if (!r79DmsGearIsDrivingPure(gearValid, gearRaw, driveGearValue, reverseGearValue)) {
    state.launchedInDrive = false;
    return {false, R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE, 0u};
  }

  if (state.launchedInDrive) {
    return {true, R79_DMS_GUARD_ACTIVE_PURE, 0u};
  }

  if (requireSpeed &&
      (!speedFreshValid || r79DmsAbsSpeedKphX100Pure(speedKphX100) <= minSpeedKphX100)) {
    return {false, R79_DMS_GUARD_WAIT_SPEED_PURE, 0u};
  }

  const uint32_t elapsedMs = (uint32_t)(nowMs - state.apEnteredMs);
  if (elapsedMs < launchDelayMs) {
    return {false, R79_DMS_GUARD_WAIT_DELAY_PURE, launchDelayMs - elapsedMs};
  }

  state.launchedInDrive = true;
  return {true, R79_DMS_GUARD_ACTIVE_PURE, 0u};
}
