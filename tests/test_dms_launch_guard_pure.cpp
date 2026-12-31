#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "r79_dms_composition_pure.h"
#include "p4_can_mode_pure.h"
#include "tesla_can_fields_pure.h"
#include "runtime_gate_pure.h"
#include "mode_h_pure.h"

static constexpr uint8_t GEAR_INVALID = 0u;
static constexpr uint8_t GEAR_P = 1u;
static constexpr uint8_t GEAR_R = 2u;
static constexpr uint8_t GEAR_N = 3u;
static constexpr uint8_t GEAR_D = 4u;
static constexpr uint8_t GEAR_SNA = 7u;

static void testParkWaitDoesNotBurnLaunchTimer() {
  R79DmsLaunchGuardStatePure s = {};

  // Tap "Start FSD from Park" at t=1000ms; car waits 5s in P for pedestrian
  r79DmsLaunchGuardObserveApPure(s, true, true, 1000u);
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 6000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  // Shifts to D at t=6500ms, still 0 km/h -> timer MUST NOT have started
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 0, 6500u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // Creeping at exactly 2.00 km/h or rolling back in D (-1.00 km/h) -> WAIT_SPEED
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 200, 7000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, -100, 7100u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // Boundary: 2.01 km/h (minSpeed + 1) at t=8000ms -> 3000ms timer starts NOW
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 201, 8000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 3000u);

  // Stale speed during WAIT_DELAY -> must reset timer
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, false, 500, 9000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);
  assert(!s.movingInDrive);

  // Resumes moving > 2 km/h at t=10000ms -> needs full 3000ms from t=10000ms
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 10000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 3000u);

  // CRITICAL C1 regression: out-of-order nowMs < movingStartedMs (1ms cross-core skew)
  // MUST clamp to 0ms elapsed, NEVER underflow to 0xFFFFFFFF and bypass 3s delay!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 9999u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 3000u && !s.launchedInDrive);

  // Clamped timestamp freshness: producer timestamp 1ms ahead must NOT underflow!
  assert(r79DmsTimestampFreshPure(9999u, 10000u, 1000u));
  assert(!r79DmsTimestampFreshPure(10000u, 0u, 1000u));  // 0 sentinel always invalid
  assert(r79DmsTimestampFreshPure(11000u, 10000u, 1000u));
  assert(!r79DmsTimestampFreshPure(11001u, 10000u, 1000u));

  // Read-only PeekPure must NEVER mutate live state!
  const R79DmsLaunchGuardStatePure beforePeek = s;
  auto peek = r79DmsLaunchGuardPeekPure(
      s, true, true, true, true, true, GEAR_D, true, true, 800, 15000u);
  assert(peek.allowed && peek.reason == R79_DMS_GUARD_ACTIVE_PURE);
  assert(s.movingInDrive == beforePeek.movingInDrive &&
         s.movingStartedMs == beforePeek.movingStartedMs &&
         s.launchedInDrive == beforePeek.launchedInDrive);

  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 800, 12999u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 1u);

  // t=13000ms: 3 full seconds of steady D forward motion > 2 km/h -> ACTIVE & LATCHED!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1200, 13000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);
  assert(s.launchedInDrive);

  // Mid-drive red light stop in D (0 km/h) or brief stale speed post-latch: stays ACTIVE!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 0, 45000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, false, 0, 46000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // Stale gear post-latch -> MUST immediately disarm mid-drive (fail-closed)
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, false, GEAR_D, true, true, 5000, 47000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);
  assert(!s.launchedInDrive);
}

static void testReverseOutThreePointTurnAndAutopark() {
  R79DmsLaunchGuardStatePure s = {};

  // 1. Reverse out of head-in parking spot (P -> R -> D): zero TX in P and R!
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_R, true, true, -500, 5000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  // Shifts to D and moves forward > 2 km/h for 3s -> activates cleanly
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 400, 8000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 600, 11000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // 2. Mid-drive 3-point U-turn or destination Autopark (D -> R -> D / P):
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_R);
  assert(!s.launchedInDrive && !s.movingInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_R, true, true, -400, 20000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  // After U-turn shifts back to D and drives > 2 km/h for 3s -> resumes smoothly
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 24000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 900, 27000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // Neutral / invalid gear observe immediately disarms
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_N);
  assert(!s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_N, true, true, 500, 28000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  // Re-latch then observe gearValid=false -> disarms
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 29000u);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 32000u);
  assert(d.allowed);
  r79DmsLaunchGuardObserveGearPure(s, false, GEAR_D);
  assert(!s.launchedInDrive);
}

static void testDisablePathsProfilesWraparoundAndOverlays() {
  R79DmsLaunchGuardStatePure s = {};

  // Latch active, then disable DMS mid-drive -> OFF & requires fresh 3s on re-enable
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 5000, 1000u);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 5000, 4000u);
  assert(d.allowed);
  d = r79DmsLaunchGuardStepPure(
      s, false, true, true, true, true, GEAR_D, true, true, 5000, 5000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_OFF_PURE && !s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 5000, 5100u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE && d.remainingDelayMs == 3000u);

  // profileSupported=false & apStateValid=false -> OFF
  d = r79DmsLaunchGuardStepPure(
      s, true, false, true, true, true, GEAR_D, true, true, 5000, 9000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_OFF_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, false, true, true, GEAR_D, true, true, 5000, 9000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_OFF_PURE);

  // ObserveAp with apStateValid=false resets latch
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, false, false, 0, 10000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, false, false, 0, 13000u);
  assert(d.allowed && s.launchedInDrive);
  r79DmsLaunchGuardObserveApPure(s, false, true, 13500u);
  assert(!s.launchedInDrive);

  // Custom launchDelayMs == 0 activates immediately once in D > 2 km/h
  r79DmsLaunchGuardResetPure(s);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 20000u, GEAR_D, 0u, 200);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // millis() uint32_t wraparound across 0xFFFFFFFF -> 0x00000000
  r79DmsLaunchGuardResetPure(s);
  const uint32_t t0 = 0xFFFFF800u;
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1000, t0);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 3000u);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1000, t0 + 2999u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE && d.remainingDelayMs == 1u);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1000, t0 + 3000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // Reason name mappings (all 6 enum values + unknown default)
  assert(std::strcmp(r79DmsGuardReasonNamePure(R79_DMS_GUARD_OFF_PURE), "OFF") == 0);
  assert(std::strcmp(r79DmsGuardReasonNamePure(R79_DMS_GUARD_WAIT_GEAR_D_PURE), "WAIT_GEAR_D") == 0);
  assert(std::strcmp(r79DmsGuardReasonNamePure(R79_DMS_GUARD_WAIT_SPEED_PURE), "WAIT_SPEED") == 0);
  assert(std::strcmp(r79DmsGuardReasonNamePure(R79_DMS_GUARD_WAIT_DELAY_PURE), "WAIT_DELAY") == 0);
  assert(std::strcmp(r79DmsGuardReasonNamePure(R79_DMS_GUARD_ACTIVE_PURE), "ACTIVE") == 0);
  assert(std::strcmp(r79DmsGuardReasonNamePure(R79_DMS_GUARD_WAIT_BUS_PURE), "WAIT_BUS") == 0);
  assert(std::strcmp(r79DmsGuardReasonNamePure(99u), "OFF") == 0);

  // Stock disposition matrix
  assert(r79DmsStockDispositionPure(false, true, false, false) == R79_DMS_STOCK_NONE_PURE);
  assert(r79DmsStockDispositionPure(true, true, true, false) == R79_DMS_STOCK_R79_OWNED_PURE);
  assert(r79DmsStockDispositionPure(true, true, false, false) == R79_DMS_STOCK_DMS_ONLY_PURE);
  assert(r79DmsStockDispositionPure(true, true, false, true) == R79_DMS_STOCK_NONE_PURE);
  assert(r79DmsStockDispositionPure(true, false, false, false) == R79_DMS_STOCK_NONE_PURE);

  // Overlay edge cases: nullptr, non-MUX1, bit43 already 0, bit47 preserved when 0x88
  assert(!r79DmsApplyFinalOverlayPure(nullptr, true));
  uint8_t mux0[8] = {0x00, 0x00, 0x06, 0x00, 0x00, 0x08, 0x1E, 0x80};
  assert(!r79DmsApplyFinalOverlayPure(mux0, true) && mux0[5] == 0x08);
  uint8_t alreadyZero[8] = {0x01, 0x00, 0x06, 0x00, 0x00, 0x00, 0x1E, 0x80};
  assert(!r79DmsApplyFinalOverlayPure(alreadyZero, true) && alreadyZero[5] == 0x00);
  uint8_t withBit47[8] = {0x01, 0x00, 0x06, 0x00, 0x00, 0x88, 0x1E, 0x80};
  assert(r79DmsApplyFinalOverlayPure(withBit47, true));
  assert(withBit47[5] == 0x80 && withBit47[2] == 0x06);  // bit43 cleared, bit47/18/19 untouched
}

static void testHalfRangeTimestampStaleness() {
  const uint32_t stampMs = 1000u;
  // Half-range (24.855 days) and near-full-range (49.7 days) MUST be stale, NOT 0 ms!
  assert(!r79DmsTimestampFreshPure(stampMs + 0x80000000u, stampMs, 3000u));
  assert(!r79DmsTimestampFreshPure(stampMs + 0xFFFF0000u, stampMs, 3000u));
  // Minor cross-core reverse skew (<= 50 ms) clamps to 0 ms (fresh)
  assert(r79DmsTimestampFreshPure(1000u, 1020u, 3000u));
  assert(r79DmsTimestampFreshPure(1000u, 1050u, 3000u));
  // Reverse skew > 50 ms (100 ms) is NOT clamped to 0 ms -> stale
  assert(!r79DmsTimestampFreshPure(1000u, 1100u, 3000u));
}

static void testZeroMillisWraparoundStart() {
  R79DmsLaunchGuardStatePure s = {};
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 0u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(s.movingInDrive && s.movingStartedMs == 1u);

  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 2999u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);

  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 3001u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE && s.launchedInDrive);
}

static void testSub300msSpeedDipObserverResetsTimer() {
  R79DmsLaunchGuardStatePure s = {};
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(s.movingInDrive && s.movingStartedMs == 1000u);

  // Brief tap brake at 2.00 km/h (<= 200 threshold) between 0x3FD frames resets timer
  r79DmsLaunchGuardObserveSpeedPure(s, true, true, 200);
  assert(!s.movingInDrive && s.movingStartedMs == 0u);

  // Speed recovers before 3s from t=1000 -> MUST restart full 3000ms timer, never latch early!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 4100u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE && d.remainingDelayMs == 3000u);

  // Invalid speed also resets pre-latch timer
  r79DmsLaunchGuardObserveSpeedPure(s, true, false, 800);
  assert(!s.movingInDrive && s.movingStartedMs == 0u);
}

static void testPostLatchSpeedDipDoesNotDisarm() {
  R79DmsLaunchGuardStatePure s = {};
  (void)r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 1000u);
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 4000u);
  assert(d.allowed && s.launchedInDrive);

  r79DmsLaunchGuardObserveSpeedPure(s, true, true, 0);
  assert(s.launchedInDrive);
  r79DmsLaunchGuardObserveSpeedPure(s, true, false, 0);
  assert(s.launchedInDrive);
}

static void testGearInvalidAndSnaDisarm() {
  R79DmsLaunchGuardStatePure s = {};
  auto latch = [&]() {
    r79DmsLaunchGuardResetPure(s);
    (void)r79DmsLaunchGuardStepPure(
        s, true, true, true, true, true, GEAR_D, true, true, 500, 1000u);
    auto d = r79DmsLaunchGuardStepPure(
        s, true, true, true, true, true, GEAR_D, true, true, 500, 4000u);
    assert(d.allowed && s.launchedInDrive);
  };

  latch();
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_SNA);
  assert(!s.launchedInDrive && !s.movingInDrive);

  latch();
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_INVALID);
  assert(!s.launchedInDrive && !s.movingInDrive);

  latch();
  r79DmsLaunchGuardObserveGearPure(s, false, GEAR_D);
  assert(!s.launchedInDrive && !s.movingInDrive);
}

static void testYlCan2ReceiveOnlyAndTorqueChecksum() {
  // Model Y L physical CAN 2 (index 1 = BODY) is ALWAYS receive-only!
  assert(p4CanReceiveOnlyPure(true, 1u, false) == true);
  assert(p4CanReceiveOnlyPure(true, 0u, false) == false);
  assert(p4CanReceiveOnlyPure(true, 2u, false) == false);

  // 0x370 additive checksum equals (sum(byte0..6) + 0x73) & 0xFF
  // and 0x372 equals (sum(byte0..6) + 0x75) & 0xFF
  const uint8_t frame[8] = {0x12, 0x34, 0x08, 0x02, 0x40, 0x00, 0x05, 0x00};
  const uint16_t s7 = (uint16_t)(frame[0] + frame[1] + frame[2] + frame[3] +
                                 frame[4] + frame[5] + frame[6]);
  assert(teslaAdditiveChecksumPure(0x370u, frame) == (uint8_t)((s7 + 0x73u) & 0xFFu));
  assert(teslaAdditiveChecksumPure(0x372u, frame) == (uint8_t)((s7 + 0x75u) & 0xFFu));
}

static void testEpas370RealModelYlFrames() {
  Epas370TelemetryPure tel = {};

  // Real 2026 Model Y L frame from P4-CAN_CANA_TX_TRACE.csv:
  // 11 FB 08 2F 60 05 52 6D -> SAS=+0.5 deg, QF=1, HO=1, torque=+0.45 Nm, EAC=2
  const uint8_t f1[8] = {0x11, 0xFB, 0x08, 0x2F, 0x60, 0x05, 0x52, 0x6D};
  assert(epas370DecodeTelemetryPure(f1, 8u, tel));
  assert(tel.sasValid && tel.sasDeciDeg == 5 && tel.absTorqueRaw == 45u &&
         tel.eacStatus == 2u && tel.handsOnLevel == 1u);

  // Real 2026 Model Y L frame from P4-CAN_CAN_ERRORS.json (v3.48.9-YL-FSD.3):
  // 11 FC 07 CA 5F EE 55 F3 -> SAS=-1.8 deg, QF=1, HO=1, torque=-0.56 Nm, EAC=2
  const uint8_t f2[8] = {0x11, 0xFC, 0x07, 0xCA, 0x5F, 0xEE, 0x55, 0xF3};
  assert(epas370DecodeTelemetryPure(f2, 8u, tel));
  assert(tel.sasValid && tel.sasDeciDeg == -18 && tel.absTorqueRaw == 56u &&
         tel.eacStatus == 2u && tel.handsOnLevel == 1u);

  // Real frame showing old aggressive Mode H HO=2 / -2.19 Nm peak:
  // 12 01 07 27 9F F2 56 9B -> SAS=-1.4 deg, QF=1, HO=2, torque=-2.19 Nm, EAC=2
  const uint8_t f3[8] = {0x12, 0x01, 0x07, 0x27, 0x9F, 0xF2, 0x56, 0x9B};
  assert(epas370DecodeTelemetryPure(f3, 8u, tel));
  assert(tel.sasValid && tel.sasDeciDeg == -14 && tel.absTorqueRaw == 219u &&
         tel.eacStatus == 2u && tel.handsOnLevel == 2u);

  // Uncalibrated QF=0 or SNA SAS=0x3FFF must mark sasValid=false
  uint8_t badQf[8] = {0x01, 0xFB, 0x08, 0x02, 0x20, 0x00, 0x52, 0x00};
  assert(epas370DecodeTelemetryPure(badQf, 8u, tel) && !tel.sasValid);
  uint8_t snaSas[8] = {0x11, 0xFB, 0x08, 0x02, 0x3F, 0xFF, 0x52, 0x00};
  assert(epas370DecodeTelemetryPure(snaSas, 8u, tel) && !tel.sasValid);
  assert(!epas370DecodeTelemetryPure(f1, 6u, tel));
  assert(!epas370DecodeTelemetryPure(nullptr, 8u, tel));
}

static void testSteeringGuardStraightCurveLaneChangeAndSettle() {
  NagSteeringGuardStatePure sg = {};
  auto makeTel = [](int16_t deciDeg, uint16_t absTrq = 10u, uint8_t eac = 2u, bool valid = true) {
    Epas370TelemetryPure t = {};
    t.sasValid = valid;
    t.sasDeciDeg = deciDeg;
    t.absTorqueRaw = absTrq;
    t.eacStatus = eac;
    t.handsOnLevel = 0u;
    return t;
  };

  // 1. Straight cruising with realistic 0.1-0.2 deg micro-jitter at 100 Hz: NEVER blocks
  for (uint32_t t = 1000u; t <= 3000u; t += 10u) {
    const int16_t jitter = (int16_t)(-17 + (int)((t / 100u) % 3u)); // -1.7..-1.5 deg
    assert(!nagSteeringGuardObservePure(sg, makeTel(jitter, 15u, 2u), t));
  }

  // 2. Smooth highway curve entry (-1.7 deg -> +4.3 deg over 2.0 s = 3.0 deg/s): NEVER blocks
  for (uint32_t dt = 10u; dt <= 2000u; dt += 10u) {
    const int16_t ang = (int16_t)(-17 + (int)((dt * 60u) / 2000u));
    assert(!nagSteeringGuardObservePure(sg, makeTel(ang, 25u, 2u), 3000u + dt));
  }

  // 3. FSD 14.3.8 highway lane change (+4.3 deg -> +12.3 deg over 400 ms = 20 deg/s):
  //    MUST trip rate trigger within <= 120 ms, stay held across turn + 1000 ms settle!
  bool tripped = false;
  uint32_t tripDt = 0u;
  for (uint32_t dt = 10u; dt <= 400u; dt += 10u) {
    const int16_t ang = (int16_t)(43 + (int)((dt * 80u) / 400u));
    const bool blocked = nagSteeringGuardObservePure(sg, makeTel(ang, 25u, 2u), 5000u + dt);
    if (blocked && !tripped) {
      tripped = true;
      tripDt = dt;
    }
  }
  assert(tripped && tripDt <= 120u && (sg.lastTriggerMask & NAG_STEER_TRIG_RATE) != 0u);
  // Hold straight at +12.3 deg; settles after rate clears + 1000 ms cooldown
  uint32_t tCur = 5400u;
  // Advance 260 ms so ring rate drops to 0 deg/s; record exact lastTriggerMs
  for (uint32_t k = 10u; k <= 260u; k += 10u) {
    assert(nagSteeringGuardObservePure(sg, makeTel(123, 10u, 2u), tCur + k));
  }
  const uint32_t settleAt = sg.lastTriggerMs + NAG_STEER_SETTLE_MS_PURE;
  assert(nagSteeringGuardObservePure(sg, makeTel(123, 10u, 2u), settleAt - 10u));
  assert(!nagSteeringGuardObservePure(sg, makeTel(123, 10u, 2u), settleAt));

  // 4. Steady tight ramp/turn |sas| >= 25.0 deg blocks even at 0 deg/s
  nagSteeringGuardResetPure(sg);
  assert(nagSteeringGuardObservePure(sg, makeTel(-250, 10u, 2u), 10000u));
  assert((sg.lastTriggerMask & NAG_STEER_TRIG_ANGLE) != 0u);
  assert(nagSteeringGuardObservePure(sg, makeTel(-100, 10u, 2u), 10990u));
  assert(!nagSteeringGuardObservePure(sg, makeTel(-100, 10u, 2u), 11000u));

  // 5. High genuine OEM stock torque (>= 0.80 Nm) blocks immediately on frame 1
  nagSteeringGuardResetPure(sg);
  assert(!nagSteeringGuardObservePure(sg, makeTel(0, 79u, 2u), 20000u));
  assert(nagSteeringGuardObservePure(sg, makeTel(0, 80u, 2u), 20010u));
  assert((sg.lastTriggerMask & NAG_STEER_TRIG_TORQUE) != 0u);

  // 6. EPAS EAC_INHIBITED (0) and EAC_FAULT (3) block immediately; uncalibrated SAS still allows torque/EAC guard
  nagSteeringGuardResetPure(sg);
  assert(!nagSteeringGuardObservePure(sg, makeTel(0, 5u, 2u, false), 30000u));
  assert(nagSteeringGuardObservePure(sg, makeTel(0, 5u, 3u, false), 30010u));
  assert((sg.lastTriggerMask & NAG_STEER_TRIG_EAC) != 0u);
  nagSteeringGuardResetPure(sg);
  assert(nagSteeringGuardObservePure(sg, makeTel(0, 5u, 0u, false), 31000u));
  assert((sg.lastTriggerMask & NAG_STEER_TRIG_EAC) != 0u);

  // 7. uint32_t millis() wraparound + >300 ms gap reset (no false rate trigger)
  nagSteeringGuardResetPure(sg);
  uint32_t tw = UINT32_MAX - 500u;
  for (int i = 0; i < 40; ++i) {
    assert(!nagSteeringGuardObservePure(sg, makeTel(0, 10u, 2u), tw));
    tw += 10u;
  }
  // 500 ms gap + jump from 0 deg to +15 deg: stale ring cleared so NO false rate spike
  tw += 500u;
  assert(!nagSteeringGuardObservePure(sg, makeTel(150, 10u, 2u), tw));
  // Trigger right before wrap and verify settle clears cleanly after wrap
  // (UINT32_MAX - 100u) + 1000u wraps to 899u (since UINT32_MAX == -1 mod 2^32)
  assert(nagSteeringGuardObservePure(sg, makeTel(150, 90u, 2u), UINT32_MAX - 100u));
  assert(nagSteeringGuardObservePure(sg, makeTel(150, 10u, 2u), 898u));
  assert(!nagSteeringGuardObservePure(sg, makeTel(150, 10u, 2u), 899u));

  // 8. Real 2026 Model Y L replay (t=3871.008..3873.729s from P4-CAN_CAN_ERRORS.json):
  //    Gentle left bend (<=3 deg/s) MUST stay open; right swing at 3873.2s (6.1 deg/s)
  //    MUST trip ACTIVE_STEER BEFORE Mode H ramped negative at 3873.5s!
  nagSteeringGuardResetPure(sg);
  struct ReplayPt { uint32_t ms; int16_t sasDeciDeg; };
  const ReplayPt realYl[] = {
    {1008u, -25}, {1108u, -25}, {1209u, -25}, {1308u, -28}, {1417u, -29},
    {1518u, -29}, {1619u, -31}, {1718u, -32}, {1817u, -33}, {1917u, -33},
    {2018u, -36}, {2119u, -38}, {2217u, -38}, {2319u, -38}, {2417u, -37},
    {2517u, -35}, {2618u, -32}, {2717u, -30}, {2917u, -22}, {3119u, -12},
    {3219u,  -6}, {3318u,  -3}, {3417u,   1}, {3517u,   3}, {3617u,   6},
    {3716u,  10},
  };
  bool trippedBeforeRamp = false;
  for (const auto &pt : realYl) {
    const bool blocked = nagSteeringGuardObservePure(sg, makeTel(pt.sasDeciDeg, 15u, 2u), pt.ms);
    if (pt.ms <= 2717u) assert(!blocked); // straight & gentle <=3 deg/s curve stays open
    if (pt.ms <= 3417u && blocked) trippedBeforeRamp = true;
    if (pt.ms >= 3517u) assert(blocked);  // stays paused through 3873.5..3873.7s!
  }
  assert(trippedBeforeRamp && (sg.lastTriggerMask & NAG_STEER_TRIG_RATE) != 0u);
}

static void testModeHFsdSafeDefaultsMigrationAndCarrierCap() {
  const ModeHConfigPure d = modeHDefaultConfigPure();
  assert(modeHConfigValidPure(d));
  assert(d.base.peakMinRaw == 110u && d.base.peakMaxRaw == 155u);
  assert(d.carrierMinRaw == 10u && d.carrierMaxRaw == 40u);
  assert(d.hoPolicy == MH_HO_THRESHOLD_1 && d.ho1ThresholdRaw == 40u);
  assert(d.visualRescueEnabled && d.visualRescueDelayMs == 500u);

  // Exact upstream v18 defaults MUST migrate automatically on OTA upgrade
  ModeHConfigPure v18 = d;
  v18.base.peakMinRaw = 180u;
  v18.base.peakMaxRaw = 260u;
  v18.carrierMinRaw = 10u;
  v18.carrierMaxRaw = 60u;
  v18.hoPolicy = MH_HO_TIERED_1_2;
  v18.ho1ThresholdRaw = 40u;
  v18.ho2ThresholdRaw = 200u;
  assert(modeHMigrateV18DefaultPure(v18));
  assert(v18.base.peakMinRaw == 110u && v18.base.peakMaxRaw == 155u &&
         v18.carrierMaxRaw == 40u && v18.hoPolicy == MH_HO_THRESHOLD_1);

  // Custom user LAB tuning MUST NOT be overwritten by migration
  ModeHConfigPure custom = d;
  custom.base.peakMinRaw = 180u;
  custom.base.peakMaxRaw = 240u; // customized
  custom.carrierMaxRaw = 60u;
  custom.hoPolicy = MH_HO_TIERED_1_2;
  assert(!modeHMigrateV18DefaultPure(custom));
  assert(custom.base.peakMaxRaw == 240u && custom.hoPolicy == MH_HO_TIERED_1_2);

  // 20,000 steps of default Mode H MUST NEVER emit HO >= 2 and never exceed peakMaxRaw (1.55 Nm)
  ModeHStatePure s = {};
  modeHInitPure(s, 0x12345678u);
  uint32_t txCount = 0u;
  for (uint32_t i = 0u; i < 20000u; ++i) {
    const uint32_t nowMs = 1000u + i * 10u;
    const uint16_t stockRaw = (uint16_t)(2050 + ((i % 2u) ? 15 : -15));
    const auto r = modeHStepPure(s, d, nowMs, stockRaw, true, true, true, 1200u, 0u, 0u, false);
    if (r.tx) {
      txCount++;
      assert(r.hoLevel <= 1u);
      const uint16_t absOut = modeHHandsOnAbsTorqueRawPure(r.raw);
      assert(absOut <= d.base.peakMaxRaw);
    }
  }
  assert(txCount > 15000u);

  // Carrier defense-in-depth cap: extreme stock torque spike (+1.50 Nm) + carrier never exceeds peakMaxRaw (1.55 Nm)
  const uint16_t spikedCarrier = modeHCarrierOutputPure(s, d, (uint16_t)(2050u + 150u));
  assert(modeHHandsOnAbsTorqueRawPure(spikedCarrier) <= d.base.peakMaxRaw);
}

int main() {
  testParkWaitDoesNotBurnLaunchTimer();
  testReverseOutThreePointTurnAndAutopark();
  testDisablePathsProfilesWraparoundAndOverlays();
  testHalfRangeTimestampStaleness();
  testZeroMillisWraparoundStart();
  testSub300msSpeedDipObserverResetsTimer();
  testPostLatchSpeedDipDoesNotDisarm();
  testGearInvalidAndSnaDisarm();
  testYlCan2ReceiveOnlyAndTorqueChecksum();
  testEpas370RealModelYlFrames();
  testSteeringGuardStraightCurveLaneChangeAndSettle();
  testModeHFsdSafeDefaultsMigrationAndCarrierCap();
  std::puts("PASS: test_dms_launch_guard_pure (all C-01..T-01 + FSD 14.3.8 steering guard & Mode H safe defaults/migration cases)");
  return 0;
}
