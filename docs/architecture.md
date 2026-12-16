# Architecture: Pure Panda FSD Hybrid Control + Isolated C3 845

## 1. Design Boundaries

Target platform:
- **Vehicle**: Tesla Model Y (HW4, FSD 14+, 3-bit `0x488` auto-fingerprinted with Legacy/FSD14 2-bit compatibility).
- **Hardware**: Comma 3 (**Dos**, STM32F4, bxCAN, internal USB) and Comma 3X (**Tres**, STM32H7, FDCAN, internal SPI + USB).
- **Zero openpilot**: No `openpilot`, `sunnypilot`, `cereal`, `pandad`, `card`, `selfdrived`, or `modeld`.

### Two Physically & Logically Isolated Domains

1. **Real-Time Control Domain (`core/` + `firmware/` on Panda MCU)**
   - Owns the physical harness bypass relay (`set_intercept_relay`) and CAN Bus 0 ↔ Bus 2 forwarding.
   - Executes `hybrid_fwd_transform()` directly in the CAN RX forwarding path (`Modify-on-Forward`), preserving OEM `0x488` 50 Hz cadence, phase, and 4-bit rolling counter.
   - Completely ignores 845 heartbeats for safety state; protected by internal CAN RX checks (checksum, counter, freshness, dual-speed comparison) + STM32 IWDG.

2. **Monitoring & Video Domain (`host/` on Snapdragon 845)**
   - Treated as a general-purpose Linux computer that **must never affect Panda real-time operation**.
   - Receives non-blocking read-only telemetry packets (`FsdTelemetryV1` v2 at 10 Hz + per-forwarded-`0x488` `FsdSteerEventV1` at 50 Hz) and mirrored CAN frames (SPSC atomic ring buffers drop on overflow without backpressuring CAN).
   - Provides two focused functions:
     - **Panda CAN & Telemetry Monitor / Plotter**: real-time & replay visualization of lateral signals (`θ_fsd`, `θ_out`, `angle_override`, `internalSAS`, `torsionBarTorque`, `handsOnLevel`, `eacStatus`), longitudinal signals (`vEgo`, `DAS_setSpeed`, `DAS_accelMin/Max`, `DAS_accState`, `DAS_aebEvent`, brake/gas), and other detected vehicle/ADAS signals (`DAS_autopilotState`, `DAS_autoLaneChangeState`, blindspot, fused speed limit, gear, blinkers, voltage, fault flags).
     - **Standalone Video Recorder**: independent segmented dashcam recording stamped with the same `CLOCK_MONOTONIC` reference for frame-accurate correlation against CAN curves.

## 2. CAN Contract (Tesla Model Y Party CAN)

| CAN ID | Name | Bus | Freq | DLC | Checksum / Counter | First-Version Handling |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `0x488` | `DAS_steeringControl` | 2 → 0 | 50 Hz | 4 | Byte 3 / Byte 2[3:0] | Modify in-place only in `COOP_ACTIVE` / `COOP_RETURNING`; otherwise bit-exact pass-through |
| `0x2B9` | `DAS_control` | 2 → 0 | 25 Hz | 8 | Byte 7 / Byte 6[7:5] | Observe (`accState`, `aebEvent`, `accelMin/Max`, `setSpeed`) + bit-exact pass-through |
| `0x27D` | `APS_eacMonitor` | 2 → 0 | 10 Hz | 3 | Byte 2 / Byte 1[3:0] | Bit-exact pass-through |
| `0x39B` | `DAS_status` | 2 → 0 | 10 Hz | 8 | Byte 7 / Byte 6[7:4] | Observe (`autopilotState`, `autoLaneChangeState`, `handsOnState`, blindspot, speed limit) + pass-through |
| `0x370` | `EPAS3S_sysStatus` | 0 → 2 | 100 Hz | 8 | Byte 7 / Byte 6[3:0] | Observe (`internalSAS`, `torsionBarTorque`, `handsOnLevel`, `eacStatus`, `eacErrorCode`, `steeringFault`) + pass-through |
| `0x257` | `DI_speed` | 0 → 2 | 50 Hz | 8 | Byte 0 / Byte 1[3:0] | Observe primary speed & gas pedal + pass-through |
| `0x155` | `ESP_B` | 0 → 2 | 50 Hz | 8 | Byte 7 / Byte 6[7:4] | Observe redundant speed (`wheelSpeedsQF`) & standstill + pass-through |
| `0x145` | `ESP_status` | 0 → 2 | 50 Hz | 8 | Byte 0 / Byte 1[3:0] | Observe driver brake (`ESP_driverBrakeApply == 2`) + pass-through |
| `0x286` | `DI_state` | 0 → 2 | 10 Hz | 8 | Byte 0 / Byte 1[3:0] | Observe `DI_cruiseState` & Summon `DI_autoparkState` + pass-through |
| `0x118` | `DI_systemStatus` | 0 → 2 | 100 Hz | 8 | Byte 0 / Byte 1[3:0] | Observe `DI_gear` (Park unlock gate) & `DI_accelPedalPos` + pass-through |
| `0x311` | `UI_warning` | 0 → 2 | 10 Hz | 7 | Byte 0 / Byte 1[3:0] | Observe blinkers, buckle, door status + pass-through |
| `0x221` | `VCFRONT_LVPowerState` | 0 | 10 Hz | 8 | Byte 7 / Byte 6[7:4] | Observe `VCFRONT_vehiclePowerState == 3` (Drive ignition) |
| `0x489` / `0x054` | 3-bit protocol markers | 2 / 0 | — | 8 | Presence fingerprint | Auto-select 3-bit `DAS_steeringControlType` (`data[2] >> 5`); in `AUTO` mode `steer_proto` stays `FSD_STEER_PROTO_UNKNOWN` (modifications blocked) until positively fingerprinted |

### Sign Convention Lock
On Tesla Party CAN, `DAS_steeringAngleRequest`, `EPAS3S_internalSAS`, and `EPAS3S_torsionBarTorque` all use **clockwise/right-positive** polarity.
Inside `core/`, all physical quantities (`steering_angle_deg`, `steering_torque_nm`, `desired_angle_deg`, `angle_override_deg`) use **counter-clockwise/left-positive** polarity (matching vehicle dynamics and openpilot conventions), negated exactly once at the CAN decode/encode boundary in `core/tesla_can.h`.

## 3. State Machine (`core/hybrid_fsm.h`)

1. `HYBRID_STATE_BOOT_BYPASS` — Hardware relay unpowered (physical OEM direct connection). Detects harness orientation, Drive ignition (`0x221`), and steering protocol width (`0x489`/`0x054`).
2. `HYBRID_STATE_ARMING_WAIT` — Waits until all required RX streams are healthy for `>= 500 ms` **and** neither OEM TACC nor FSD is active (`defer_intercept`), preventing relay transition glitches during an active OEM session.
3. `HYBRID_STATE_PASSTHROUGH` — Relay open, software forwarding 100% bit-exact pass-through. Active whenever not intervening or whenever AEB / Autopark / Summon / brake / non-active FSD holds.
4. `HYBRID_STATE_COOP_ACTIVE` — Active FSD (`DAS_autopilotState ∈ {3,4,5,6}` and `0x488 ctrl_type != NONE`), healthy EPAS (`eacStatus ∈ {2,4}`), driver torque above deadzone (`> 0.5 Nm`) and below hard-exit threshold (`< 4.5 Nm`). Modifies `0x488` in-place with `θ_out = θ_fsd + angle_override`, bounded by speed-dependent override cap and ISO 11270 VM limits.
5. `HYBRID_STATE_COOP_RETURNING` — Driver torque dropped back inside deadzone; smoothly ramps `angle_override` back toward `0` within ISO 11270 limits and returns to `PASSTHROUGH` once `|angle_override| <= 0.1°`.
6. `HYBRID_STATE_FAULT_BYPASS` — Any safety fault (critical CAN lag/checksum/counter failure, speed mismatch `> 2.0 m/s`, OEM `DAS_autopilotState ∈ {14,15}`, EPAS fault, internal limiter violation). Immediately releases hardware relay (`set_intercept_relay(false)`) and latches until a clean power-off/ignition cycle.

## 4. Host Isolation Rules (`core/host_gate.h`)

- **Always allowed**: reading health, `FsdTelemetryV1` / `FsdSteerEventV1`, fault ring snapshot, mirrored CAN RX buffer, fan speed request (bounded).
- **Locked (fail-closed at boot, on stale signals, and whenever driving / not parked)**:
  - Maintenance unlock requires positively validated fresh `0x155` standstill AND either fresh `0x221` ignition-off OR fresh `0x118` `GEAR_P` with idle OEM ADAS.
  - Any Host CAN TX packet (hard-disabled in Route 1).
  - Safety mode changes (`0xdc`, `0xdf`), MCU reset (`0xd1`), DFU/bootstub entry (`0xd8`), Flash config writes.
