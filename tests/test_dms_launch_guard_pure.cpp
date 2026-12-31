#include <cassert>
#include <cstdint>
#include <cstdio>

#include "r79_dms_composition_pure.h"

static constexpr uint8_t GEAR_P = 1u;
static constexpr uint8_t GEAR_R = 2u;
static constexpr uint8_t GEAR_N = 3u;
static constexpr uint8_t GEAR_D = 4u;

static void testParkStartFsdSequence() {
  R79DmsLaunchGuardStatePure s = {};

  // 1. In Park before AP engages: OFF
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, false, true, GEAR_P, true, true, 0, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_OFF_PURE);

  // 2. Tap "Start FSD from Park": AP flips active while still in P (0 km/h)
  r79DmsLaunchGuardObserveApPure(s, true, true, 2000u);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 2000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  // Even 10 seconds in Park while AP is active: STILL blocked!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 12000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  // 3. Reset and test typical Park -> D -> creep -> >2 km/h -> >=3 s sequence
  r79DmsLaunchGuardResetPure(s);
  r79DmsLaunchGuardObserveApPure(s, true, true, 10000u);

  // t=+0.5s: shifts to D, still 0 km/h
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 0, 10500u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // t=+1.5s: creeping at exactly 2.00 km/h (boundary must still hold!)
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 200, 11500u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // t=+2.5s: rolling at 4.00 km/h (> 2.00 km/h), but within first 3000 ms of AP
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 400, 12500u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 500u);

  // t=+2.999s: still 1 ms left
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 600, 12999u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 1u);

  // t=+3.000s: D gear, > 2.00 km/h, >= 3000 ms -> ACTIVE & LATCHED!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 600, 13000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);
  assert(d.remainingDelayMs == 0u);
  assert(s.launchedInDrive);

  // 4. Mid-drive red-light stop in D (0 km/h while AP stays active): stays ACTIVE!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 0, 45000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // 5. Destination park/reverse (shifts to R or P): immediately unlatches!
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_R);
  assert(!s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_R, true, true, 300, 46000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  // Shifting back to D at 0 km/h does NOT re-arm until speed > 2 km/h again
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 0, 47000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // Re-launch in D (> 2 km/h), then shift to N -> immediately unlatches
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 300, 48000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_N);
  assert(!s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_N, true, true, 300, 48500u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);
}

static void testHighwayEngageAndReset() {
  R79DmsLaunchGuardStatePure s = {};

  // Engage AP while cruising in D at 80 km/h: holds for 3000 ms settle window
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 8000, 50000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 3000u);

  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 8000, 53000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // AP disengages -> immediate reset
  r79DmsLaunchGuardObserveApPure(s, true, false, 60000u);
  assert(!s.apSessionActive && !s.launchedInDrive);

  // Re-engage in Park -> blocked again
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 61000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);
}

static void testFailClosedAndWraparound() {
  R79DmsLaunchGuardStatePure s = {};

  // Stale gear -> blocked
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, false, GEAR_D, true, true, 5000, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);

  // Stale speed when requireSpeed=true -> blocked
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, false, 5000, 5000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // Profile without Party speed (requireSpeed=false) -> still enforces D + 3s delay
  r79DmsLaunchGuardResetPure(s);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, false, false, 0, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, false, false, 0, 4000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // DMS toggle disabled -> OFF and clears latch
  d = r79DmsLaunchGuardStepPure(
      s, false, true, true, true, true, GEAR_D, true, true, 5000, 5000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_OFF_PURE);
  assert(!s.apSessionActive && !s.launchedInDrive);

  // millis() uint32_t wraparound across 0xFFFFFFFF -> 0x00000000
  r79DmsLaunchGuardResetPure(s);
  const uint32_t t0 = 0xFFFFF800u;  // 2048 ms before wrap
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1000, t0);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 3000u);

  const uint32_t t1 = t0 + 2999u;  // wrapped past 0
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1000, t1);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 1u);

  const uint32_t t2 = t0 + 3000u;
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1000, t2);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // Verify 0x3FD mux1 bit43 overlay with R79 disabled (bit47 stays 0!)
  uint8_t stock[8] = {0x01, 0x00, 0x06, 0x00, 0x00, 0x08, 0x1E, 0x80};
  assert(!r79DmsApplyFinalOverlayPure(stock, false));
  assert(stock[5] == 0x08);  // untouched when guarded!
  assert(r79DmsApplyFinalOverlayPure(stock, true));
  assert(stock[5] == 0x00);  // bit43 cleared, bit47 NEVER set!
  assert(stock[2] == 0x06);  // bit18 & bit19 untouched!
}

int main() {
  testParkStartFsdSequence();
  testHighwayEngageAndReset();
  testFailClosedAndWraparound();
  std::puts("PASS: test_dms_launch_guard_pure (Park-start guard, latch, fail-closed, wraparound, bit43-only)");
  return 0;
}
