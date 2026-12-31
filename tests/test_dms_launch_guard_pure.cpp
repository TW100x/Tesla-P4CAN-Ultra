#include <cassert>
#include <cstdint>
#include <cstdio>

#include "r79_dms_composition_pure.h"

static constexpr uint8_t GEAR_P = 1u;
static constexpr uint8_t GEAR_R = 2u;
static constexpr uint8_t GEAR_N = 3u;
static constexpr uint8_t GEAR_D = 4u;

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

  // Creeping at exactly 2.00 km/h -> boundary stays WAIT_SPEED
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 200, 7000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

  // Crosses > 2.00 km/h at t=8000ms -> 3000ms timer starts NOW (full 3000ms left!)
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 250, 8000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 3000u);

  // Stops briefly for crossing pedestrian at t=9500ms -> timer resets!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 100, 9500u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);
  assert(!s.movingInDrive);

  // Resumes moving > 2 km/h at t=10000ms -> needs full 3000ms from t=10000ms
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 500, 10000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 3000u);

  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 800, 12999u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_DELAY_PURE);
  assert(d.remainingDelayMs == 1u);

  // t=13000ms: 3 full seconds of steady D forward motion > 2 km/h -> ACTIVE & LATCHED!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 1200, 13000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);
  assert(s.launchedInDrive);

  // Mid-drive red light stop in D (0 km/h while FSD stays active): stays ACTIVE!
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, true, 0, 45000u);
  assert(d.allowed && d.reason == R79_DMS_GUARD_ACTIVE_PURE);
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

  // 2. Mid-drive 3-point U-turn or destination Autopark (D -> R -> D or D -> R -> P):
  //    R gear immediately pauses TX (zero interference with reverse / Autopark!)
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

  // Neutral or Park immediately disarms
  r79DmsLaunchGuardObserveGearPure(s, true, GEAR_N);
  assert(!s.launchedInDrive);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_N, true, true, 500, 28000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);
}

static void testFailClosedWraparoundAndOverlay() {
  R79DmsLaunchGuardStatePure s = {};

  // Non-FSD/AP -> OFF
  auto d = r79DmsLaunchGuardStepPure(
      s, true, true, true, false, true, GEAR_D, true, true, 5000, 1000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_OFF_PURE);

  // Stale gear / stale speed -> fail-closed
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, false, GEAR_D, true, true, 5000, 2000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_GEAR_D_PURE);
  d = r79DmsLaunchGuardStepPure(
      s, true, true, true, true, true, GEAR_D, true, false, 5000, 3000u);
  assert(!d.allowed && d.reason == R79_DMS_GUARD_WAIT_SPEED_PURE);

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

  // AP disengage immediately resets latch
  r79DmsLaunchGuardObserveApPure(s, true, false, t0 + 4000u);
  assert(!s.launchedInDrive && !s.movingInDrive);

  // Verify bit43-only overlay (bit47/18/19 untouched!)
  uint8_t stock[8] = {0x01, 0x00, 0x06, 0x00, 0x00, 0x08, 0x1E, 0x80};
  assert(!r79DmsApplyFinalOverlayPure(stock, false));
  assert(stock[5] == 0x08);
  assert(r79DmsApplyFinalOverlayPure(stock, true));
  assert(stock[5] == 0x00 && stock[2] == 0x06);
}

int main() {
  testParkWaitDoesNotBurnLaunchTimer();
  testReverseOutThreePointTurnAndAutopark();
  testFailClosedWraparoundAndOverlay();
  std::puts("PASS: test_dms_launch_guard_pure (D-only, post-move 3s timer, red-light latch, R/P/N guard)");
  return 0;
}
