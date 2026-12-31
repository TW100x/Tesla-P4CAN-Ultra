#pragma once
// Local minimal fork profile for Model Y L (SOP11) + FSD 14.3.8.
// Keeps ONLY:
//   - DMS disable (0x3FD mux1 bit43 on VH / CAN 1)
//   - Nag Killer torque mode (0x370 ONLY on PARTY / CAN 3; TSL9 0x399 & scroll 0x3C2 disabled)
//   - AP Forced High Beam (0x3E9 / 0x249 on VH / CAN 1; dynamic brake light disabled)
//   - High-Beam Strobe (0x3C2 mux1 / 0x249 on VH / CAN 1)
//   - Read-only vehicle telemetry & diagnostics (speed/gear/torque/AP,
//     battery health, thermal read-only view, OLED HUD & 0-100 timer,
//     CAN inspector, research/driver-monitor capture, USB logger, board diag)
//   - Essential system services (profile, Wi-Fi/sleep, OTA, GPIO, reboot/reset)
//
// Set any flag below to 1 to re-enable it at compile time.

#ifndef P4_FORK_STRICT_TX_ALLOWLIST
#define P4_FORK_STRICT_TX_ALLOWLIST  1
#endif
#ifndef P4_ENABLE_NAG_TSL9
#define P4_ENABLE_NAG_TSL9           0
#endif
#ifndef P4_ENABLE_NAG_SCROLL_ASSIST
#define P4_ENABLE_NAG_SCROLL_ASSIST  0
#endif

// DMS Park-start launch guard (prevents breaking FSD 14.3.8 "Start FSD from Park"):
// Holds off 0x3FD mux1 bit43=0 while in P/R/N, while speed <= 2.00 km/h, or until
// the car has moved forward in D (> 2.00 km/h) continuously for >= 3000 ms under
// active FSD/AP. Once launched, stays latched across mid-drive red-light stops in D,
// and immediately disarms on FSD/AP exit, shifting to P/R/N (protecting reverse-out
// and Autopark), DMS disable, or CAN recovery.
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
#define P4_ENABLE_LIGHTING           1
#endif
#ifndef P4_ENABLE_DYNAMIC_BRAKE
#define P4_ENABLE_DYNAMIC_BRAKE      0
#endif
#ifndef P4_ENABLE_WINK_WIPER
#define P4_ENABLE_WINK_WIPER         0
#endif
#ifndef P4_ENABLE_STROBE
#define P4_ENABLE_STROBE             1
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
