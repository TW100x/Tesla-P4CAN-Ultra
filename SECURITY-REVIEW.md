# Security Review: v3.48.9-YL-FSD.2

**Repository:** `TW100x/Tesla-P4CAN-Ultra`
**Branch / commit reviewed:** `main` / `7256961db9b8c5334213c0fd94c693bb942ad8e7`
**Review type:** Static adversarial review; no vehicle or active-CAN testing.

## Findings

### Medium — DMS launch-guard check is not bound to final transmission

**Locations:** `vehicle_logic.h`, `r79DmsLaunchGuardAdvance()` (lines 392–442), `r79DmsApplyFinal()` (450–452), `r79ApGateTransmitOnce()` (4248–4266), and `r79LabDirectTwaiTransmitOnce()` (4341–4371).

**Trigger and execution path:** The launch guard samples AP/gear/speed and checks its reset generation. After that check returns, a gear transition to P/R/N or AP disengagement can occur before the downstream send path admits the composed `0x3FD` frame. The report found no final generation/state recheck immediately before the priority transmission.

**Potential vehicle impact:** A stale DMS frame with bit 43 cleared could be transmitted after the guard should have disarmed, potentially interfering with DMS/camera checks during a gear or AP transition. Static review does not establish that this race is reproducible on the target vehicle or that the ECU will accept the frame.

**Minimal remediation:** Bind the guard generation and validated state to TX admission, then recheck the generation and required AP/gear state immediately before controller load. Cancel the frame when the generation changed or the guard is no longer valid. Add a deterministic concurrency test for transitions between composition and TX admission.

### Medium (unconfirmed) — dashboard embedded-source identity test may compare different variants

**Locations:** `index_html.h` (line 4), `tests/test_dashboard.py` (lines 23–24), and `tools/build_dashboard.py` (lines 7–18).

**Trigger and evidence:** The review observed that the embedded dashboard does not equal `dashboard_source.html`; the build script reportedly selects `zh-CN/dashboard_source.zh-CN.html` by default. Comparing the generated header against the English source can therefore fail even when the embedded Chinese dashboard is correct.

**Potential vehicle impact:** If the embedded UI is actually stale, users could see controls or status text inconsistent with the backend API. The reported evidence does not establish that this occurs: it may be a test-source selection mismatch, not a shipped UI defect.

**Minimal remediation:** Make the dashboard identity test compare `index_html.h` against the exact source variant selected by the build configuration, and test both English and Chinese generation paths.

## Scope and limits

The review examined the reported TX allowlist/send paths, R79 compile-time disable and HTTP gate, NAG target-ID constraints, DMS reset points, NVS loading/validation, dashboard identity checks, and the DMS launch-guard pure tests. No bypass of the reviewed allowlist wrappers was reported. That is not proof that every runtime path or hardware behavior is safe.

The review did not validate CAN timing, controller-loaded TX behavior, ECU acceptance, DMS signal semantics, real dual-core scheduling, or vehicle behavior. The pure tests do not establish those properties. The R79 host test and variant-build checks were also not completed in the reported environment.

## Recommendation

**No-Go for direct real-vehicle testing at this revision.** Resolve or disprove the DMS check-to-send race and verify the dashboard source identity first. Then validate the transmit boundary and DMS transitions on an isolated CAN/HIL bench before any vehicle test.
