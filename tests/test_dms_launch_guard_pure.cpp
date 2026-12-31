#include <cassert>
#include <cstdint>
#include <cstdio>

#include "r79_dms_composition_pure.h"

static constexpr uint8_t GEAR_P = 1u;
static constexpr uint8_t GEAR_R = 2u;
static constexpr uint8_t GEAR_N = 3u;
static constexpr uint8_t GEAR_D = 4u;

static void testParkStartFsdAndThreePointTurn() {
  R79DmsLaunchGuardStatePure s = {};

  // 1. In Park before FSD/AP engages: OFF
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, false, true, GEAR_P, true, true, 0, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_OFF_PURE);

  // 2. Tap "Start FSD from Park": FSD flips active while still in P (0 km/h)
  r79DmsLaunchGuardObserveApPure(s, true, true, 2000u);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 2000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE);

  // Even 10 seconds in Park while FSD is active: STILL blocked!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 12000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE);

  // 3. Reset and test Park -> D -> creep -> >2 km/h -> >=3 s sequence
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

  // t=+2.5s: rolling at 4.00 km/h (> 2.00 km/h), but within first 3000 ms of FSD/AP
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

  // 4. Mid-drive red-light stop in D (0 km/h while FSD stays active): stays ACTIVE!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 0, 45000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // 5. Autonomous FSD 3-point U-turn (D -> R -> D) while FSD remains active:
  //    stays smoothly ACTIVE (does NOT flap bit43 0->1->0 mid-turn!)
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_R);
  assert(s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_R, true, true, -450, 46000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // Shift back to D -> still smoothly ACTIVE
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_D);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 47000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // 6. Destination auto-park (shifts to P) or Neutral (N) -> immediately unlatches!
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_N);
  assert(!s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_N, true, true, 300, 48000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE);

  // Re-launch, then shift to P -> immediately unlatches!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 300, 49000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_P);
  assert(!s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 49500u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE);
}

static void testReverseOutOfParkingSpot() {
  R79DmsLaunchGuardStatePure s = {};

  // Start FSD from Park in a head-in spot: P -> R (signed negative speed on 0x257!)
  r79DmsLaunchGuardObserveApPure(s, true, true, 1000u);
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_P, true, true, 0, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE);

  // Shifts to R, still creeping at -2.00 km/h (boundary -> hold)
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_R, true, true, -200, 2000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // Reversing at -3.50 km/h (> 2.00 km/h magnitude), t=+2.5s -> wait 3s delay
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_R, true, true, -350, 3500u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 500u);

  // At t=+3.0s while moving in R at -3.50 km/h -> launches cleanly!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_R, true, true, -350, 4000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // Driver manually disengages FSD to back up manually -> immediately resets!
  r79DmsLaunchGuardObserveApPure(s, true, false, 5000u);
  assert(!s.apSessionActive && !s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, false, true, GEAR_R, true, true, -500, 5100u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_OFF_PURE);
}

static void testHighwayEngageAndFailClosed() {
  R79DmsLaunchGuardStatePure s = {};

  // Highway engage in D at 80 km/h: 3s settle window
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 8000, 50000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 8000, 53000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // Stale gear -> fail-closed
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, false, GEAR_D, true, true, 5000, 54000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DRIVE_GEAR_PURE);

  // Stale speed when requireSpeed=true -> fail-closed
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, false, 5000, 55000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // millis() uint32_t wraparound across 0xFFFFFFFF -> 0x00000000
  r79DmsLaunchGuardResetPure(s);
  const uint32_t t0 = 0xFFFFF800u;
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1000, t0);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1000, t0 + 3000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);

  // Verify bit43-only overlay (bit47/18/19 untouched!)
  uint8_t stock[8] = {0x01, 0x00, 0x06, 0x00, 0x00, 0x08, 0x1E, 0x80};
  assert(!r79DmsApplyFinalOverlayPure(stock, false));
  assert(stock[5] == 0x08);
  assert(r79DmsApplyFinalOverlayPure(stock, true));
  assert(stock[5] == 0x00 && stock[2] == 0x06);
}

int main() {
  testParkStartFsdAndThreePointTurn();
  testReverseOutOfParkingSpot();
  testHighwayEngageAndFailClosed();
  std::puts("PASS: test_dms_launch_guard_pure (Park-start, R reverse out, 3-point U-turn, |speed|, wraparound)");
  return 0;
}
