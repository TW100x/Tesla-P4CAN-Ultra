#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Wi-Fi Smart Power-Save / Auto-Sleep (Feature 3)
//   - Optional Low TX Power mode (11 dBm vs standard 19.5 dBm) to cut
//     ESP32-C5/C6 heat & power draw inside the cabin (independent toggle).
//   - Optional Drive-Gear (D/R) Auto-Off switch: sleeps SoftAP 3 s after
//     entering D/R and auto-restores immediately when shifted back to P.
//   - Optional Idle Auto-Sleep: stops SoftAP after N idle minutes (0 clients).
//   - Uses WiFi.softAPdisconnect(false) so ESP-Hosted transport & BLE remain
//     intact (never tears down Hosted).
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define ULTRA_WIFI_NS         "ultra"
#define ULTRA_WIFI_KEY_ON     "wifiSlpOn"
#define ULTRA_WIFI_KEY_MIN    "wifiSlpMin"
#define ULTRA_WIFI_KEY_LOWPWR "wifiLowPwr"
#define ULTRA_WIFI_KEY_DROFF  "wifiDrOff"

static volatile bool     uWifiSleepEnabled = false;
static volatile uint8_t  uWifiSleepMin = 5;   // 1..120 minutes
static volatile bool     uWifiLowPower = false;
static volatile bool     uWifiDrAutoOff = false;
static volatile bool     uWifiAsleep = false;
static volatile bool     uWifiAsleepByDrive = false;
static volatile uint32_t uWifiLastActiveMs = 0;
static volatile uint32_t uWifiSleepEnterMs = 0;
static volatile uint32_t uWifiDriveSinceMs = 0;
static volatile uint32_t uWifiParkSinceMs = 0;
static volatile uint32_t uWifiLastConfigMs = 0;
static volatile bool     uWifiWasCanSilent = false;
static volatile uint32_t uWifiWakeCount = 0;

static void ultraWifiSleepLoad() {
  Preferences p;
  if (!p.begin(ULTRA_WIFI_NS, true)) return;
  uWifiSleepEnabled = p.getBool(ULTRA_WIFI_KEY_ON, false);
  uint8_t m = p.getUChar(ULTRA_WIFI_KEY_MIN, 5);
  uWifiLowPower = p.getBool(ULTRA_WIFI_KEY_LOWPWR, false);
  uWifiDrAutoOff = p.getBool(ULTRA_WIFI_KEY_DROFF, false);
  p.end();
  if (m < 1) m = 1; else if (m > 120) m = 120;
  uWifiSleepMin = m;
  p4NetworkLowTxPower = uWifiLowPower;
  p4NetworkApplyTxPower();
  uWifiLastActiveMs = (uint32_t)millis();
}

static bool ultraWifiSleepSave(bool on, uint8_t minutes, bool lowPower, bool drAutoOff) {
  if (minutes < 1) minutes = 1; else if (minutes > 120) minutes = 120;
  Preferences p;
  if (!p.begin(ULTRA_WIFI_NS, false)) return false;
  const bool ok = p.putBool(ULTRA_WIFI_KEY_ON, on) == sizeof(bool) &&
                  p.putUChar(ULTRA_WIFI_KEY_MIN, minutes) == 1 &&
                  p.putBool(ULTRA_WIFI_KEY_LOWPWR, lowPower) == sizeof(bool) &&
                  p.putBool(ULTRA_WIFI_KEY_DROFF, drAutoOff) == sizeof(bool);
  p.end();
  if (ok) {
    const uint32_t now = (uint32_t)millis();
    uWifiSleepEnabled = on;
    uWifiSleepMin = minutes;
    uWifiLowPower = lowPower;
    uWifiDrAutoOff = drAutoOff;
    p4NetworkLowTxPower = lowPower;
    p4NetworkApplyTxPower();
    uWifiLastActiveMs = now;
    uWifiLastConfigMs = now ? now : 1u;
    uWifiDriveSinceMs = 0;
  }
  return ok;
}

static void ultraWifiTouch() {
  uWifiLastActiveMs = (uint32_t)millis();
}

static bool uWifiSleepFailed = false;
static bool ultraWifiSleepNow(bool byDrive = false) {
  if (uWifiAsleep) return true;
  // Safe on ESP-Hosted: stop AP without tearing down Hosted/BLE transport.
  uWifiAsleep = WiFi.softAPdisconnect(false);
  uWifiSleepFailed = !uWifiAsleep;
  if (!uWifiAsleep) { ultraWifiTouch(); return false; }
  uWifiAsleepByDrive = byDrive;
  uWifiSleepEnterMs = (uint32_t)millis();
  uWifiWasCanSilent = false;
  uWifiParkSinceMs = 0;
  P4CAN_SERIAL_PRINTF("[Ultra WiFi] AP entered power-save sleep (reason=%s)\n",
                      byDrive ? "drive_gear" : "idle_or_manual");
  return true;
}

static bool ultraWifiShouldAutoWake(uint32_t now) {
  if (!uWifiAsleep) return false;
  if ((uint32_t)(now - uWifiSleepEnterMs) < 3000u) return false;
  const uint32_t lastCan = (uint32_t)__atomic_load_n(&lastCanFrameMs, __ATOMIC_RELAXED);
  const bool canLive = (lastCan != 0u) && ((uint32_t)(now - lastCan) < 2500u);
  if (!canLive) {
    uWifiParkSinceMs = 0;
    if (lastCan == 0u || (uint32_t)(now - lastCan) >= 15000u) {
      uWifiWasCanSilent = true;
    }
    return false;
  }
  // Vehicle resumed CAN after >=15 s sleep -> always auto-wake AP
  if (uWifiWasCanSilent) return true;
  if (uWifiAsleepByDrive) {
    // Slept because vehicle entered D/R: wake cleanly once shifted back to P for >=1 s
    if (gateParked) {
      if (uWifiParkSinceMs == 0u) uWifiParkSinceMs = now ? now : 1u;
      if ((uint32_t)(now - uWifiParkSinceMs) >= 1000u) return true;
    } else {
      uWifiParkSinceMs = 0;
    }
    return false;
  }
  // Slept via idle timeout / manual: wake when driving starts unless D/R auto-off is enabled
  if (!gateParked && !uWifiDrAutoOff) return true;
  return false;
}

static void ultraWifiMarkAwake() {
  uWifiAsleep = false;
  uWifiAsleepByDrive = false;
  uWifiSleepFailed = false;
  uWifiWasCanSilent = false;
  uWifiDriveSinceMs = 0;
  uWifiParkSinceMs = 0;
  uWifiWakeCount++;
  ultraWifiTouch();
}

static void ultraWifiSleepTick() {
  if (canMaintenanceActive()) return;
  if (uWifiAsleep || !p4NetworkApStarted) return;
  const uint32_t now = (uint32_t)millis();

  // 1. Optional D/R gear auto-off (debounced 3 s; 10 s grace after changing Wi-Fi settings)
  if (uWifiDrAutoOff) {
    const uint32_t lastCan = (uint32_t)__atomic_load_n(&lastCanFrameMs, __ATOMIC_RELAXED);
    const bool canLive = (lastCan != 0u) && ((uint32_t)(now - lastCan) < 2500u);
    const uint8_t gear = uKdGear;
    const bool inDriveGear = canLive && !gateParked && (gear == 2u || gear == 4u);
    const bool configGrace = (uWifiLastConfigMs != 0u) && ((uint32_t)(now - uWifiLastConfigMs) < 10000u);
    if (inDriveGear && !configGrace) {
      if (uWifiDriveSinceMs == 0u) uWifiDriveSinceMs = now ? now : 1u;
      if ((uint32_t)(now - uWifiDriveSinceMs) >= 3000u) {
        ultraWifiSleepNow(true);
        return;
      }
    } else {
      uWifiDriveSinceMs = 0;
    }
  } else {
    uWifiDriveSinceMs = 0;
  }

  // 2. Optional idle-minutes auto-sleep (only when 0 stations connected)
  if (!uWifiSleepEnabled) return;
  if (WiFi.softAPgetStationNum() > 0) {
    uWifiLastActiveMs = now;
    return;
  }
  const uint32_t limitMs = (uint32_t)uWifiSleepMin * 60000u;
  if ((uint32_t)(now - uWifiLastActiveMs) >= limitMs) {
    ultraWifiSleepNow(false);
  }
}

static String ultraWifiSleepStatsJson() {
  const uint32_t now = (uint32_t)millis();
  const uint32_t clients = p4NetworkApStarted && !uWifiAsleep ? (uint32_t)WiFi.softAPgetStationNum() : 0u;
  const uint32_t limitMs = (uint32_t)uWifiSleepMin * 60000u;
  const uint32_t elapsed = (uint32_t)(now - uWifiLastActiveMs);
  const uint32_t remainSec = (!uWifiSleepEnabled || uWifiAsleep || clients > 0 || elapsed >= limitMs)
      ? 0u : (limitMs - elapsed) / 1000u;
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("enabled", uWifiSleepEnabled);
  jw.u32("minutes", uWifiSleepMin);
  jw.boolean("lowPower", uWifiLowPower);
  jw.u32("txPowerDbm", uWifiLowPower ? 11u : 20u);
  jw.boolean("drAutoOff", uWifiDrAutoOff);
  jw.boolean("asleep", uWifiAsleep);
  jw.boolean("asleepByDrive", uWifiAsleepByDrive);
  jw.boolean("sleepFailed", uWifiSleepFailed);
  jw.u32("clients", clients);
  jw.u32("remainSec", remainSec);
  jw.u32("wakeCount", uWifiWakeCount);
  jw.finish();
  return json;
}
