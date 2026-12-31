# Corrective Security Review: v3.48.9-YL-FSD.2

**Repository:** `TW100x/Tesla-P4CAN-Ultra`
**Code commit reviewed:** `7256961db9b8c5334213c0fd94c693bb942ad8e7`
**Review type:** Static source review; no vehicle or active-CAN testing.

## Corrections to the prior review

The prior DMS check-to-send race finding is withdrawn. It incorrectly treated `r79ApGateTransmitOnce()` and `r79LabDirectTwaiTransmitOnce()` as live send paths. With `P4_ENABLE_R79_MODE=0`, `r79FastReactiveGateOpen()` returns false at `vehicle_logic.h:4484-4488`; short-circuit evaluation prevents those functions from reaching their priority send calls (`vehicle_logic.h:4249-4266`, `4341-4371`). The actual DMS-only path is `r79ProcessStockFrame()` → `r79DmsOnlyTransmit()` → `mux1DisplayTransmit()` (`vehicle_logic.h:4879-4913`, `can_runtime.h:758-764`).

On that path, `mux1DisplayTransmit()` holds `canTxBarrierMutex` while it performs the final DMS overlay and calls `p4CanSendMux1B()` (`vehicle_logic.h:193-224`). The relevant gear/AP writers acquire the same barrier before updating their state (`vehicle_logic.h:3196-3219`, `3234-3259`, `3276-3300`; `can_runtime.h:24-48`; `vehicle_logic.h:5379-5394`). The driver admits only an idle MUX1 frame and loads it under its spinlock, otherwise returning `ESP_ERR_TIMEOUT` without queueing (`p4_twai_driver.c:1113-1155`). No software check-to-hardware-load race was established. Once a frame is loaded in the controller, however, software cannot recall that in-flight hardware transmission.

The prior dashboard mismatch finding is also withdrawn. `index_html.h` decompresses byte-for-byte to `zh-CN/dashboard_source.zh-CN.html` (541,328 bytes; SHA-256 `cb3c5da3524829720d3939cc835fa8683f8836d85f7f7d8d61998ac4933ba204`). `tests/test_dashboard.py:23-24` compares against the English `dashboard_source.html`, which is not the shipped Chinese variant. That mismatch is not evidence of an embedded UI defect.

## Finding

### High — YL DMS launch guard does not receive its required gear/AP state

**Locations:** `can_runtime.h:832-842`; `can_core.h:1588-1604`, `1834-1845`; `vehicle_logic.h:1608-1626`, `3168-3173`, `381-442`, `4879-4886`; `r79_dms_composition_pure.h:112-140`.

**Trigger and execution path:** On the YL topology, `activeCanBIsChassis()` is false: CAN B maps to physical CAN 1 / VEHICLE, while the standard-profile CAN B is CHASSIS (`p4_can.h:60-64`; `vehicle_profile.h:328-330`). `can_runtime.h:832-842` dispatches `0x118`/`0x186` to `handle280()`/`handle390()` and `0x399` to `handle921()` only when `activeCanBIsChassis()` is true. Consequently those functions do not publish YL gear/AP state. YL Party `0x399` instead reaches `nagUpdateApState()` (`can_core.h:1840-1845`), which updates `nagCtx.apState` but not `dasAutopilotStateValid` or `gateAPActive` (`can_core.h:1588-1604`). `nagApGateSnapshot()` reads only those latter fields (`vehicle_logic.h:3168-3173`). Likewise, `r79DmsGearSnapshot()` reads only `gear118*`/`gear186*` (`vehicle_logic.h:1608-1626`), whose handlers are not called for YL. The launch-guard step requires valid active AP and confirmed D gear, and returns disarmed otherwise (`r79_dms_composition_pure.h:122-140`). Therefore the DMS-only route exits before `mux1DisplayTransmit()` and cannot clear bit 43 on the intended YL topology.

**Potential vehicle impact:** The configured DMS-disable feature remains inactive on the target YL; the vehicle continues using its original camera-monitoring behavior. With the default NAG policy (`ignoreApState=false`), Mode H also sees invalid AP state and is held off by its AP eligibility gate (`can_core.h:1927-1930`). This is fail-closed (no unauthorized frame), but it defeats the stated core features.

**Minimal remediation:** Add explicit YL routing for gear frames from CAN 1 / VEHICLE to the guarded gear-state publisher, and publish YL Party `0x399` AP state into the same authoritative gate state used by `nagApGateSnapshot()` (or change the snapshot to use a validated, fresh YL-specific AP source). Keep updates serialized against `canTxBarrierMutex`. Add route-level tests proving YL `0x118` and Party `0x399` make the guard inputs valid, while standard-profile behavior and loss-of-signal fail-closed behavior remain unchanged.

## CAN3 / TSL9 configuration note

`P4_ENABLE_ISA_SUPPRESSION=0` prevents ISA suppression, but it does not compile-disable the separate TSL9 NAG method. `nagCfgLoad()` retains a valid stored method and enabled state when the active profile supports it (`can_core.h:1306-1316`, `1353-1375`, `1209-1222`); YL is explicitly TSL9-capable (`vehicle_profile.h:111-114`). If NVS selects enabled TSL9, YL Party `0x399` can still be transformed for hands-on relief and transmitted through the guarded native-A path (`can_core.h:1731-1766`). This is distinct from ISA suppression and is confined by the TX allowlist (`p4_can.h:250-255`). It is intentional if TSL9 NAG remains in scope; it is not an absolute “no 0x399 TX” guarantee.

The reviewed Mode H torque path validates the target ID at runtime (`can_core.h:1851-1857`, `1861-1871`) and sends through the guarded Native-A path, while the YL allowlist admits only `0x370`, `0x372`, and the supported TSL9 `0x399` on CAN3 (`p4_can.h:250-255`). The YL BODY/CAN 2 controller is installed LISTEN_ONLY (`p4_can.h:120-138`).

## Recommendation

**No-Go for the intended YL feature test at this revision** because the DMS launch guard's YL gear/AP inputs are not published by the current dispatch. The earlier lock-race and dashboard findings are not valid. After correcting the YL source routing, verify signal freshness and the DMS/NAG gates on a bench before vehicle use.
