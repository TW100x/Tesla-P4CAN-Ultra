#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "r79_dms_composition_pure.h"
#include "p4_can_mode_pure.h"
#include "tesla_can_fields_pure.h"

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
  std::puts("PASS: test_dms_launch_guard_pure (all C-01..T-01 safety, half-range wrap, speed-dip, SNA/INVALID gear, CAN2-RO, checksum cases)");
  return 0;
}
