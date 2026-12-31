#pragma once
#include <stdint.h>
#include "tesla_can_fields_pure.h"

// can a rx mode pure
static constexpr uint8_t CAN_A_RX_IMMEDIATE = 1u;
static constexpr uint8_t canARxReadBatchBudgetPure() {
  return CAN_A_RX_IMMEDIATE;
}

// runtime gate pure
// Host-testable AP state validity helpers. AP/NOA/manual state remains latched
// until the active topology receives a newer DAS_status frame or the relevant
// CAN recovery boundary invalidates that authorization.
static inline bool dasStateApActivePure(bool valid, uint8_t state4) {
  if (!valid) return false;
  return teslaApStateActivePure(state4);
}

static inline bool dasStateNoaPure(bool valid, uint8_t state4) {
  return valid && state4 == 5;
}

static inline bool dasStateAutosteerPure(bool valid, uint8_t state4) {
  return valid && state4 == 3;
}

static inline bool dasStateManualPure(bool valid, uint8_t state4) {
  if (!valid) return false;
  return state4 == 0 || state4 == 1 || state4 == 2 || state4 == 8 || state4 == 9 || state4 == 14;
}

enum NagSkipReasonPure : uint8_t {
  NAG_SKIP_NONE = 0,
  NAG_SKIP_DISABLED = 1,
  NAG_SKIP_BOOT_DELAY = 2,
  NAG_SKIP_WARMUP = 3,
  NAG_SKIP_SELF_FRAME = 4,
  NAG_SKIP_HANDS_ON = 5,
  NAG_SKIP_AP_INVALID = 6,
  NAG_SKIP_AP_INACTIVE = 7,
  NAG_SKIP_DECISION = 8,
  NAG_SKIP_STOPPED = 9,
  NAG_SKIP_SPEED_STALE = 10,
  NAG_SKIP_LANE_CHANGE = 11,
  NAG_SKIP_ACTIVE_STEER = 12
};

static constexpr uint32_t NAG_LANE_CHANGE_SETTLE_MS_PURE = 1500u;

static inline bool nagAlcInProgressPure(bool alcValid, uint8_t alcState) {
  return alcValid && (alcState == 9u || alcState == 10u);
}

static inline bool nagLaneChangeBlocksPure(
    bool alcValid, uint8_t alcState, uint32_t lastAlcActiveMs,
    uint32_t nowMs, uint32_t settleMs = NAG_LANE_CHANGE_SETTLE_MS_PURE) {
  if (nagAlcInProgressPure(alcValid, alcState)) return true;
  return lastAlcActiveMs != 0u && (uint32_t)(nowMs - lastAlcActiveMs) < settleMs;
}

// FSD 14.3.8 End-to-End active-steering maneuver guard decoded directly from
// genuine 100 Hz OEM EPAS 0x370 (EPAS3S_sysStatus) frames:
//   - Byte 0 bits [5:4] = EPAS3S_internalSASQF (1 = IN_SPEC)
//   - Byte 2[3:0]:Byte 3 = EPAS3S_torsionBarTorque (0.01 Nm, offset -20.5, center 2050)
//   - Byte 4[7:6] = EPAS3S_handsOnLevel (0..3)
//   - Byte 4[5:0]:Byte 5 = EPAS3S_internalSAS (0.1 deg, offset -819.2, center 8192)
//   - Byte 6[7:5] = EPAS3S_eacStatus (0=INHIBITED, 1=AVAIL, 2=ACTIVE, 3=FAULT, ...)
static constexpr uint16_t NAG_STEER_RATE_BLOCK_DECI_DPS_PURE = 50u;    // 5.0 deg/s (calibrated on real Model Y L highway lane-change 6.1 deg/s vs straight 0..2 deg/s)
static constexpr uint16_t NAG_STEER_ANGLE_BLOCK_DECI_DEG_PURE = 250u;  // 25.0 deg
static constexpr uint16_t NAG_STEER_STOCK_TORQUE_BLOCK_RAW_PURE = 80u; // 0.80 Nm OEM torque
static constexpr uint32_t NAG_STEER_SETTLE_MS_PURE = 1000u;            // 1.0 s settle cooldown
static constexpr uint32_t NAG_STEER_WINDOW_MIN_MS_PURE = 80u;          // avoids 10 ms LSB quantization noise
static constexpr uint32_t NAG_STEER_WINDOW_MAX_MS_PURE = 250u;
static constexpr uint32_t NAG_STEER_SAMPLE_MIN_STEP_MS_PURE = 15u;     // >= 15 ms per ring slot (~240+ ms span)
static constexpr uint32_t NAG_STEER_GAP_RESET_MS_PURE = 300u;
static constexpr uint8_t  NAG_STEER_RING_CAP_PURE = 16u;

enum NagSteerTriggerBitsPure : uint8_t {
  NAG_STEER_TRIG_RATE   = 0x01u,
  NAG_STEER_TRIG_ANGLE  = 0x02u,
  NAG_STEER_TRIG_TORQUE = 0x04u,
  NAG_STEER_TRIG_EAC    = 0x08u
};

struct Epas370TelemetryPure {
  bool     sasValid;
  int16_t  sasDeciDeg;
  uint16_t absTorqueRaw;
  uint8_t  eacStatus;
  uint8_t  handsOnLevel;
};

static inline bool epas370DecodeTelemetryPure(const uint8_t *data, uint8_t dlc,
                                              Epas370TelemetryPure &out) {
  out = Epas370TelemetryPure{};
  if (!data || dlc < 7u) return false;
  const uint8_t sasQf = (uint8_t)((data[0] >> 4) & 0x03u);
  const uint16_t sasRaw = (uint16_t)(((uint16_t)(data[4] & 0x3Fu) << 8) | data[5]);
  const uint16_t torqueRaw = (uint16_t)(((uint16_t)(data[2] & 0x0Fu) << 8) | data[3]);
  out.sasValid = (sasQf == 1u) && (sasRaw != 0x3FFFu);
  out.sasDeciDeg = (int16_t)((int32_t)sasRaw - 8192);
  out.absTorqueRaw = torqueRaw >= 2050u ? (uint16_t)(torqueRaw - 2050u)
                                        : (uint16_t)(2050u - torqueRaw);
  out.eacStatus = (uint8_t)((data[6] >> 5) & 0x07u);
  out.handsOnLevel = (uint8_t)((data[4] >> 6) & 0x03u);
  return true;
}

struct NagSteeringSamplePure {
  uint32_t ms;
  int16_t  sasDeciDeg;
};

struct NagSteeringGuardStatePure {
  NagSteeringSamplePure ring[NAG_STEER_RING_CAP_PURE];
  uint8_t  ringHead;
  uint8_t  ringCount;
  bool     hasLastObserve;
  uint32_t lastObserveMs;
  uint32_t lastPushMs;
  bool     lastSasValid;
  int16_t  lastSasDeciDeg;
  uint16_t lastRateDeciDps;
  uint8_t  lastEacStatus;
  bool     holdActive;
  uint32_t lastTriggerMs;
  uint8_t  lastTriggerMask;
};

static inline void nagSteeringGuardResetPure(NagSteeringGuardStatePure &s) {
  s = NagSteeringGuardStatePure{};
}

static inline bool nagSteeringGuardObservePure(
    NagSteeringGuardStatePure &s,
    const Epas370TelemetryPure &tel,
    uint32_t nowMs,
    uint32_t settleMs = NAG_STEER_SETTLE_MS_PURE) {
  if (s.hasLastObserve) {
    const uint32_t gapMs = (uint32_t)(nowMs - s.lastObserveMs);
    if (gapMs > NAG_STEER_GAP_RESET_MS_PURE) {
      s.ringHead = 0u;
      s.ringCount = 0u;
      s.lastRateDeciDps = 0u;
    }
  }
  s.hasLastObserve = true;
  s.lastObserveMs = nowMs;
  s.lastSasValid = tel.sasValid;
  s.lastEacStatus = tel.eacStatus;

  uint16_t rateDeciDps = 0u;
  bool haveRate = false;
  if (tel.sasValid) {
    s.lastSasDeciDeg = tel.sasDeciDeg;
    // Find sample in [WINDOW_MIN, WINDOW_MAX] closest to 100 ms ago.
    uint32_t bestErr = 0xFFFFFFFFu;
    uint32_t bestDt = 0u;
    int16_t bestSas = tel.sasDeciDeg;
    for (uint8_t i = 0u; i < s.ringCount; ++i) {
      const uint8_t idx = (uint8_t)((s.ringHead + NAG_STEER_RING_CAP_PURE - 1u - i) %
                                    NAG_STEER_RING_CAP_PURE);
      const uint32_t dt = (uint32_t)(nowMs - s.ring[idx].ms);
      if (dt < NAG_STEER_WINDOW_MIN_MS_PURE) continue;
      if (dt > NAG_STEER_WINDOW_MAX_MS_PURE) continue;
      const uint32_t err = dt >= 100u ? (dt - 100u) : (100u - dt);
      if (err < bestErr) {
        bestErr = err;
        bestDt = dt;
        bestSas = s.ring[idx].sasDeciDeg;
      }
    }
    if (bestDt > 0u) {
      const int32_t delta = (int32_t)tel.sasDeciDeg - (int32_t)bestSas;
      const uint32_t absDelta = (uint32_t)(delta < 0 ? -delta : delta);
      const uint32_t computed = (absDelta * 1000u) / bestDt;
      rateDeciDps = computed > 65535u ? 65535u : (uint16_t)computed;
      haveRate = true;
    }
    if (s.ringCount == 0u || (uint32_t)(nowMs - s.lastPushMs) >= NAG_STEER_SAMPLE_MIN_STEP_MS_PURE) {
      s.ring[s.ringHead].ms = nowMs;
      s.ring[s.ringHead].sasDeciDeg = tel.sasDeciDeg;
      s.ringHead = (uint8_t)((s.ringHead + 1u) % NAG_STEER_RING_CAP_PURE);
      if (s.ringCount < NAG_STEER_RING_CAP_PURE) s.ringCount++;
      s.lastPushMs = nowMs;
    }
  } else {
    s.ringHead = 0u;
    s.ringCount = 0u;
  }
  s.lastRateDeciDps = rateDeciDps;

  uint8_t trigMask = 0u;
  if (haveRate && rateDeciDps >= NAG_STEER_RATE_BLOCK_DECI_DPS_PURE) {
    trigMask |= NAG_STEER_TRIG_RATE;
  }
  if (tel.sasValid) {
    const int32_t absAngle = tel.sasDeciDeg < 0 ? -(int32_t)tel.sasDeciDeg : (int32_t)tel.sasDeciDeg;
    if (absAngle >= (int32_t)NAG_STEER_ANGLE_BLOCK_DECI_DEG_PURE) {
      trigMask |= NAG_STEER_TRIG_ANGLE;
    }
  }
  if (tel.absTorqueRaw >= NAG_STEER_STOCK_TORQUE_BLOCK_RAW_PURE) {
    trigMask |= NAG_STEER_TRIG_TORQUE;
  }
  if (tel.eacStatus == 0u || tel.eacStatus == 3u) {
    trigMask |= NAG_STEER_TRIG_EAC;
  }

  if (trigMask != 0u) {
    s.holdActive = true;
    s.lastTriggerMs = nowMs;
    s.lastTriggerMask = trigMask;
  } else if (s.holdActive) {
    if (settleMs == 0u || (uint32_t)(nowMs - s.lastTriggerMs) >= settleMs) {
      s.holdActive = false;
    }
  }
  return s.holdActive;
}

static inline NagSkipReasonPure nagEligibilityReasonPure(
    bool enabled, bool bootDelayPassed, bool canSeen, bool isOurs,
    uint8_t handsOnState, bool apStateValid, bool apActive, bool ignoreApState = false) {
  if (!enabled) return NAG_SKIP_DISABLED;
  if (!bootDelayPassed) return NAG_SKIP_BOOT_DELAY;
  if (!canSeen) return NAG_SKIP_WARMUP;
  if (isOurs) return NAG_SKIP_SELF_FRAME;
  if (handsOnState > 1) return NAG_SKIP_HANDS_ON;
  if (!ignoreApState && !apStateValid) return NAG_SKIP_AP_INVALID;
  if (!ignoreApState && !apActive) return NAG_SKIP_AP_INACTIVE;
  return NAG_SKIP_NONE;
}

// Mode H uses exact recent-TX payload matching because WAIT/REFRACTORY can
// preserve arbitrary OEM torque while forcing HO=1. A/B/C keep their proven
// torque-table self-frame heuristic.
static inline bool nagExactRecentTxEchoPure(bool exactEchoMode, bool lastTxValid,
                                             uint32_t ageMs, const uint8_t *rx,
                                             const uint8_t *tx, uint8_t dlc) {
  if (!exactEchoMode || !lastTxValid || !rx || !tx || dlc != 8 || ageMs > 20u) return false;
  for (uint8_t i = 0; i < 8; i++) {
    if (rx[i] != tx[i]) return false;
  }
  return true;
}

static inline uint32_t nagGapMaxUpdatePure(uint32_t previousTxMs, uint32_t nowMs,
                                           uint32_t currentMaxMs) {
  if (previousTxMs == 0) return currentMaxMs;
  const uint32_t gap = (uint32_t)(nowMs - previousTxMs);
  return gap > currentMaxMs ? gap : currentMaxMs;
}

// Tesla Party CAN 0x257 DI_vehicleSpeed: Intel bit 12, length 12,
// factor 0.08 km/h, offset -40 km/h. Raw 4095 is SNA.
static inline bool nagDecodePartySpeedRawPure(const uint8_t *data, uint8_t dlc, uint16_t &rawOut) {
  if (!data || dlc < 3) return false;
  const uint16_t raw = (uint16_t)(((uint16_t)(data[1] >> 4) & 0x0Fu) | ((uint16_t)data[2] << 4));
  if (raw == 0x0FFFu) return false;
  rawOut = raw;
  return true;
}

static inline int32_t nagPartySpeedKphX100Pure(uint16_t raw) {
  // (raw * 0.08 - 40.0) * 100 = raw * 8 - 4000.
  return (int32_t)raw * 8 - 4000;
}

static inline bool nagPauseAtZeroBlocksPure(bool optionEnabled, bool speedValid,
                                             bool speedFresh, uint16_t raw) {
  return optionEnabled && speedValid && speedFresh && raw == 500u;
}

enum NativeATxResultReason : uint8_t {
  NATIVE_A_TX_OK = 0,
  NATIVE_A_TX_INVALID_MSG = 1,
  NATIVE_A_TX_MUTEX_BUSY = 2,
  NATIVE_A_TX_NATIVE_A_NOT_READY = 3,
  NATIVE_A_TX_EPOCH_MISMATCH = 4,
  NATIVE_A_TX_FRESH_MASK = 5,
  NATIVE_A_TX_SEND_ERROR = 6
};

static inline NativeATxResultReason nativeATxResultReasonPure(
    bool msgValid, bool mutexAcquired, bool nativeAReady, uint32_t currentEpoch,
    uint8_t freshMask, uint32_t expectedEpoch, bool sendOk) {
  if (!msgValid) return NATIVE_A_TX_INVALID_MSG;
  if (!mutexAcquired) return NATIVE_A_TX_MUTEX_BUSY;
  if (!nativeAReady) return NATIVE_A_TX_NATIVE_A_NOT_READY;
  if (currentEpoch != expectedEpoch) return NATIVE_A_TX_EPOCH_MISMATCH;
  if (freshMask != 0x03u) return NATIVE_A_TX_FRESH_MASK;
  if (!sendOk) return NATIVE_A_TX_SEND_ERROR;
  return NATIVE_A_TX_OK;
}
