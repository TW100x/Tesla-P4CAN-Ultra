#pragma once
// Local minimal fork profile for Model Y L (SOP11) + FSD 14.3.8.
// Keeps ONLY:
//   - DMS disable (0x3FD mux1 bit43 on VH / CAN 1)
//   - Nag Killer (0x370 / TSL9 0x399 & 0x3C2 on PARTY / CAN 3)
//   - Read-only vehicle telemetry & diagnostics (speed/gear/torque/AP,
//     battery health, thermal read-only view, OLED HUD & 0-100 timer,
//     CAN inspector, research/driver-monitor capture, USB logger, board diag)
//   - Essential system services (profile, Wi-Fi/sleep, OTA, GPIO, reboot/reset)
//
// Set any flag below to 1 to re-enable it at compile time.

#ifndef P4_FORK_STRICT_TX_ALLOWLIST
#define P4_FORK_STRICT_TX_ALLOWLIST  1
#endif

// DMS Park-start launch guard (prevents breaking FSD 14.3.8 "Start FSD from Park"):
// Holds off 0x3FD mux1 bit43=0 while in Park/Neutral (P/N), while |speed| <= 2.00 km/h,
// or during the first 3000 ms of FSD/AP engagement. Once launched in a driving gear
// (D or R, |speed| > 2.00 km/h, >= 3 s), stays latched across mid-drive red-light stops
// and autonomous FSD 3-point U-turns (D <-> R) until FSD/AP exits, gear shifts to P/N,
// DMS is turned off, or CAN recovery invalidates state.
#ifndef P4_DMS_LAUNCH_GUARD_ENABLE
#define P4_DMS_LAUNCH_GUARD_ENABLE          1
#endif
#ifndef P4_DMS_LAUNCH_DELAY_MS
#define P4_DMS_LAUNCH_DELAY_MS              3000u
#endif
#ifndef P4_DMS_LAUNCH_MIN_SPEED_KPH_X100
#define P4_DMS_LAUNCH_MIN_SPEED_KPH_X100    200
#endif

// Previously removed 6 features
#ifndef P4_ENABLE_CONTINUOUS_AP
#define P4_ENABLE_CONTINUOUS_AP      0
#endif
#ifndef P4_ENABLE_R79_MODE
#define P4_ENABLE_R79_MODE           0
#endif
#ifndef P4_ENABLE_FSD_VISUAL
#define P4_ENABLE_FSD_VISUAL         0
#endif
#ifndef P4_ENABLE_COUNTRY_OVERRIDE
#define P4_ENABLE_COUNTRY_OVERRIDE   0
#endif
#ifndef P4_ENABLE_ULC
#define P4_ENABLE_ULC                0
#endif
#ifndef P4_ENABLE_VISION_CONTROL
#define P4_ENABLE_VISION_CONTROL     0
#endif

// Additional non-DMS / non-Nag / non-telemetry features disabled for minimal fork
#ifndef P4_ENABLE_TLSSC
#define P4_ENABLE_TLSSC              0
#endif
#ifndef P4_ENABLE_AUTO_LC_293
#define P4_ENABLE_AUTO_LC_293        0
#endif
#ifndef P4_ENABLE_AUTO_BLINKER
#define P4_ENABLE_AUTO_BLINKER       0
#endif
#ifndef P4_ENABLE_PEDAL_MAP
#define P4_ENABLE_PEDAL_MAP          0
#endif
#ifndef P4_ENABLE_ISA_SUPPRESSION
#define P4_ENABLE_ISA_SUPPRESSION    0
#endif
#ifndef P4_ENABLE_SUMMON_RANGE
#define P4_ENABLE_SUMMON_RANGE       0
#endif
#ifndef P4_ENABLE_SUMMON_HEARTBEAT
#define P4_ENABLE_SUMMON_HEARTBEAT   0
#endif
#ifndef P4_ENABLE_AWAY_PARK
#define P4_ENABLE_AWAY_PARK          0
#endif
#ifndef P4_ENABLE_SMART_SHIFT
#define P4_ENABLE_SMART_SHIFT        0
#endif
#ifndef P4_ENABLE_LIGHTING
#define P4_ENABLE_LIGHTING           0
#endif
#ifndef P4_ENABLE_WINK_WIPER
#define P4_ENABLE_WINK_WIPER         0
#endif
#ifndef P4_ENABLE_STROBE
#define P4_ENABLE_STROBE             0
#endif
#ifndef P4_ENABLE_DRIVE_MODES
#define P4_ENABLE_DRIVE_MODES        0
#endif
#ifndef P4_ENABLE_REAR_BELT
#define P4_ENABLE_REAR_BELT          0
#endif
#ifndef P4_ENABLE_DRIVER_WINDOW
#define P4_ENABLE_DRIVER_WINDOW      0
#endif
#ifndef P4_ENABLE_SERVICE_MODE
#define P4_ENABLE_SERVICE_MODE       0
#endif
#ifndef P4_ENABLE_EAP_ANTI_RESTART
#define P4_ENABLE_EAP_ANTI_RESTART   0
#endif
#ifndef P4_ENABLE_PREHEAT_TX
#define P4_ENABLE_PREHEAT_TX         0
#endif
#ifndef P4_ENABLE_AMBIENT_BLE
#define P4_ENABLE_AMBIENT_BLE        0
#endif
#ifndef P4_ENABLE_S3XY_BLE
#define P4_ENABLE_S3XY_BLE           0
#endif
