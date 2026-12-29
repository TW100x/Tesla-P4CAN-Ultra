#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Rear Seatbelt Reminder Suppression
//   - BODY CAN 0x3C2 (VCLEFT_switchStatus, DLC=8, MUX 0: (d[0] & 0x03) == 0)
//   - Counterless / checksumless frame; strictly preserves MUX 1 (steering wheel
//     buttons) and front-seat bits (d[6] bits 0..3, used by Walk-Away Autopark).
//   - Suppresses selected rear occupancy 2-bit switches from ON (2) -> OFF (1):
//       bit 0 (mask 0x01): rearLeftOccupancySwitch   (d[7] bits 0..1)
//       bit 1 (mask 0x02): rearCenterOccupancySwitch (d[6] bits 6..7)
//       bit 2 (mask 0x04): rearRightOccupancySwitch  (d[7] bits 2..3)
//   - Emits ZERO CAN frames when disabled or when targeted rear seats are already OFF.
//   - Intended for cargo / pet mats / child-seat installations; passengers should
//     always wear seatbelts.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define ULTRA_RB_NS         "ultra"
#define ULTRA_RB_KEY_ON     "rearBeltOn"
#define ULTRA_RB_KEY_MASK   "rearBeltMask"

static constexpr uint8_t  URB_MASK_LEFT   = 0x01u;
static constexpr uint8_t  URB_MASK_CENTER = 0x02u;
static constexpr uint8_t  URB_MASK_RIGHT  = 0x04u;
static constexpr uint8_t  URB_MASK_ALL    = 0x07u;
static constexpr uint32_t URB_ECHO_MS     = 12u;

static portMUX_TYPE      uRbMux         = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     uRbEnabled     = false;
static volatile uint8_t  uRbSeatMask    = URB_MASK_ALL;
static volatile uint32_t uRbStockRx     = 0u;
static volatile uint32_t uRbTxOk        = 0u;
static volatile uint32_t uRbTxFail      = 0u;
static bool              uRbStockValid  = false;
static uint32_t          uRbStockMs     = 0u;
static uint8_t           uRbLastStock[8] = {};
static bool              uRbGuardValid  = false;
static uint32_t          uRbGuardMs     = 0u;
static uint8_t           uRbGuardData[8] = {};

static inline bool ultraRearBeltPatch3c2Pure(uint8_t d[8], uint8_t dlc, uint8_t seatMask) {
  if (!d || dlc != 8u || (d[0] & 0x03u) != 0u) return false;
  const uint8_t mask = (uint8_t)(seatMask & URB_MASK_ALL);
  if (mask == 0u) return false;
  const uint8_t before6 = d[6], before7 = d[7];
  if ((mask & URB_MASK_CENTER) != 0u && (((d[6] >> 6) & 0x03u) == 2u)) {
    d[6] = (uint8_t)((d[6] & 0x3Fu) | 0x40u); // 2 (ON) -> 1 (OFF)
  }
  if ((mask & URB_MASK_LEFT) != 0u && ((d[7] & 0x03u) == 2u)) {
    d[7] = (uint8_t)((d[7] & 0xFCu) | 0x01u); // 2 (ON) -> 1 (OFF)
  }
  if ((mask & URB_MASK_RIGHT) != 0u && (((d[7] >> 2) & 0x03u) == 2u)) {
    d[7] = (uint8_t)((d[7] & 0xF3u) | 0x04u); // 2 (ON) -> 1 (OFF)
  }
  return d[6] != before6 || d[7] != before7;
}

static void ultraRearBeltLoad() {
  Preferences p;
  if (!p.begin(ULTRA_RB_NS, true)) return;
  const bool en = p.getBool(ULTRA_RB_KEY_ON, false);
  uint8_t mask = p.getUChar(ULTRA_RB_KEY_MASK, URB_MASK_ALL) & URB_MASK_ALL;
  p.end();
  if (mask == 0u) mask = URB_MASK_ALL;
  portENTER_CRITICAL(&uRbMux);
  uRbEnabled = en;
  uRbSeatMask = mask;
  portEXIT_CRITICAL(&uRbMux);
}

static bool ultraRearBeltSave(bool on, uint8_t mask) {
  mask = (uint8_t)(mask & URB_MASK_ALL);
  if (mask == 0u) mask = URB_MASK_ALL;
  Preferences p;
  if (!p.begin(ULTRA_RB_NS, false)) return false;
  const bool ok = p.putBool(ULTRA_RB_KEY_ON, on) == sizeof(bool) &&
                  p.putUChar(ULTRA_RB_KEY_MASK, mask) == 1u;
  p.end();
  if (ok) {
    portENTER_CRITICAL(&uRbMux);
    uRbEnabled = on;
    uRbSeatMask = mask;
    portEXIT_CRITICAL(&uRbMux);
  }
  return ok;
}

static void ultraRearBeltResetForCanRecovery() {
  portENTER_CRITICAL(&uRbMux);
  uRbStockValid = false;
  uRbStockMs = 0u;
  uRbGuardValid = false;
  uRbGuardMs = 0u;
  portEXIT_CRITICAL(&uRbMux);
}

static void ultraRearBeltObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                                 const uint8_t *data, uint32_t rxEpoch, uint32_t ms) {
#if !P4_ENABLE_REAR_BELT
  (void)bus; (void)id; (void)dlc; (void)data; (void)rxEpoch; (void)ms;
  return;
#endif
  if (!data || bus != P4_BODY || id != 0x3C2u || dlc != 8u || (data[0] & 0x03u) != 0u) return;
  const uint32_t stamp = ms ? ms : 1u;
  bool shouldSend = false;
  uint8_t mask = URB_MASK_ALL;

  portENTER_CRITICAL(&uRbMux);
  const bool isOwnEcho = uRbGuardValid &&
      ((uint32_t)(stamp - uRbGuardMs) < URB_ECHO_MS) &&
      (memcmp(uRbGuardData, data, 8u) == 0);
  if (!isOwnEcho) {
    uRbStockRx++;
    uRbStockValid = true;
    uRbStockMs = stamp;
    memcpy(uRbLastStock, data, 8u);
    shouldSend = uRbEnabled;
    mask = uRbSeatMask;
  }
  portEXIT_CRITICAL(&uRbMux);

  if (!shouldSend) return;
  uint8_t patched[8];
  memcpy(patched, data, 8u);
  if (!ultraRearBeltPatch3c2Pure(patched, 8u, mask)) return;

  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(1)) != pdTRUE) {
    portENTER_CRITICAL(&uRbMux);
    uRbTxFail++;
    portEXIT_CRITICAL(&uRbMux);
    return;
  }
  esp_err_t err = ESP_ERR_INVALID_STATE;
  if (!canTxAdministrativeHold && !canUsbPassive() &&
      canTxBarrierState.epoch != 0u && rxEpoch == canTxBarrierState.epoch) {
    CanFrame out = {};
    out.bus = bus;
    out.can_id = 0x3C2u;
    out.can_dlc = 8u;
    memcpy(out.data, patched, 8u);
    err = p4CanSendFrame(&out);
  }
  xSemaphoreGive(canTxBarrierMutex);

  portENTER_CRITICAL(&uRbMux);
  if (err == ESP_OK) {
    uRbTxOk++;
    uRbGuardValid = true;
    uRbGuardMs = stamp;
    memcpy(uRbGuardData, patched, 8u);
  } else {
    uRbTxFail++;
  }
  portEXIT_CRITICAL(&uRbMux);
}

static String ultraRearBeltStatsJson() {
  const uint32_t now = (uint32_t)millis();
  bool en = false, valid = false;
  uint8_t mask = URB_MASK_ALL;
  uint8_t stock[8] = {};
  uint32_t rx = 0u, txOk = 0u, txFail = 0u, stockMs = 0u;

  portENTER_CRITICAL(&uRbMux);
  en = uRbEnabled;
  mask = uRbSeatMask;
  valid = uRbStockValid;
  stockMs = uRbStockMs;
  if (valid) memcpy(stock, uRbLastStock, 8u);
  rx = uRbStockRx;
  txOk = uRbTxOk;
  txFail = uRbTxFail;
  portEXIT_CRITICAL(&uRbMux);

  const bool fresh = valid && stockMs != 0u && ((uint32_t)(now - stockMs) <= 5000u);
  const uint8_t occLeft   = fresh ? (uint8_t)(stock[7] & 0x03u) : 0u;
  const uint8_t occCenter = fresh ? (uint8_t)((stock[6] >> 6) & 0x03u) : 0u;
  const uint8_t occRight  = fresh ? (uint8_t)((stock[7] >> 2) & 0x03u) : 0u;

  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("enabled", en);
  jw.u32("mask", mask);
  jw.boolean("left", (mask & URB_MASK_LEFT) != 0u);
  jw.boolean("center", (mask & URB_MASK_CENTER) != 0u);
  jw.boolean("right", (mask & URB_MASK_RIGHT) != 0u);
  jw.boolean("stockFresh", fresh);
  jw.u32("occLeft", occLeft);
  jw.u32("occCenter", occCenter);
  jw.u32("occRight", occRight);
  jw.u32("stockRx", rx);
  jw.u32("txOk", txOk);
  jw.u32("txFail", txFail);
  jw.finish();
  return json;
}
