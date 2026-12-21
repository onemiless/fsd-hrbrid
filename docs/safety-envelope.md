# Safety Envelope & FMEA (`fsd-hrbrid` M0–M3)

## 1. Vehicle Parameters (Tesla Model Y HW4)

- `wheelbase`: `2.890 m`
- `steer_ratio`: `12.0`
- `slip_factor`: `-0.000580374383851451` (matches `opendbc/safety/modes/tesla.h`)
- `0x488` control cadence: `50 Hz` (`dt = 0.02 s`)

## 2. Operating Envelope (30–120 km/h, M3 Conservative Defaults)

| Speed (km/h) | Speed (m/s) | ISO Max Lat Accel (`3.59 m/s²`, fudged `v-1`) | ISO Max Lat Jerk (`3.59 m/s³`, `/20 ms`) | Default Coop Override Cap (`max_override_deg`) | Hard Disengage Torque |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 0 (standstill) | 0.00 | 360.00° (EPAS cap) | 5.00°/20ms | 15.0° (disabled if `vEgo <= 0.1 m/s`) | 4.5 Nm / `handsOnLevel >= 3` |
| 30 | 8.33 | 136.73° | 2.73°/20ms | 12.0° | 4.5 Nm / `handsOnLevel >= 3` |
| 60 | 16.67 | 33.19° | 0.66°/20ms | 8.0° | 4.5 Nm / `handsOnLevel >= 3` |
| 90 | 25.00 | 16.52° | 0.33°/20ms | 5.0° | 4.5 Nm / `handsOnLevel >= 3` |
| 120 | 33.33 | 10.96° | 0.22°/20ms | 4.0° | 4.5 Nm / `handsOnLevel >= 3` |

*(Exact ISO 11270 checks use `fudged_speed = max(v_ego_min - 1.0, 1.0)` matching `opendbc/safety/lateral.h` so `core/safety_limits.h` enforces the exact same curvature/jerk physics as upstream Panda safety.)*

## 3. Hard Safety Invariants

1. **Zero modification outside active FSD**: If `DAS_autopilotState ∉ {3,4,5,6}` or `0x488 ctrl_type == 0`, `0x488` is forwarded bit-for-bit unmodified.
2. **Unconditional pass-through set**:
   - `DAS_aebEvent == 1` (`AEB_ACTIVE`) → immediate pass-through, clear `angle_override`.
   - `DAS_accState ∈ {5,6,9,11}` (Autopark) or `DI_autoparkState ∈ {3,4,9}` (Summon) → immediate pass-through.
   - `ESP_driverBrakeApply == 2` (driver brake) → immediate exit from `COOP_ACTIVE` / `COOP_RETURNING` to `PASSTHROUGH`.
   - `DAS_autopilotState ∈ {14, 15}` (OEM `FAULT` / `SNA`) or `EPAS3S_eacStatus == 3` (`EAC_FAULT`) or `EPAS3S_steeringFault == 1` → immediate transition to `FAULT_BYPASS` (hardware relay released).
3. **Driver always wins**:
   - `|torsionBarTorque| >= 4.5 Nm` or `handsOnLevel >= 3` or `(eacStatus == 0 && eacErrorCode == 9)` → immediate exit to `PASSTHROUGH` (zero override).
   - Continuous single intervention timeout (maximum 10.0 s, including reapplication before return completes) → force ramp back to `0` (`COOP_RETURNING`) to prevent stuck bias.
4. **Input integrity**:
   - All critical RX messages (`0x488`, `0x2B9`, `0x370`, `0x257`, `0x155`, `0x145`, `0x286`, `0x39B`) checked for checksum, rolling counter continuity (`max 5` wrong counters), quality flags (`ESP_wheelSpeedsQF`, `ESP_driverBrakeApply`, `EPAS3S_internalSASQF`), and timeout (`2.0 s` for 2 Hz `0x39B`, `1.0 s` for the other 7 critical slots, measured from the last valid sample).
   - Dual speed check trips above 2.0 m/s. ESP supplies speed magnitude. Compare DI magnitude only with fresh checksum-valid R, or while still rolling backwards for at most one second after a verified R to D transition with fresh D. Otherwise DI stays signed. Reverse gear or backward travel blocks cooperative angle changes.
5. **Host isolation**:
   - C3 Snapdragon 845 crash, reboot, hang, or SPI/USB flooding never triggers `FAULT_BYPASS` and never delays CAN forwarding.
   - Route 1 always rejects CAN TX and safety mode changes. Full config writes require fresh maintenance evidence.
   - The MCU rejects reset and DFU during active coop and its return. It rechecks at the next tick.
     Other states allow reset even at speed. Reset can interrupt forwarding, so flash only on the bench or while parked.
   - M3 accepts runtime mode selections at any time. Enabling coop leaves entry guards intact.
     Disabling it during intervention starts `COOP_RETURNING` with the last transmitted angle as reference.
     The ISO 11270 angle and rate checks remain in force. Emergency exits still take priority.
     Once disabled, coop cannot resume on reapplication of torque or enter from pass-through.

## 3b. Tesla hands-on nag (`TeslaKillNag` / `TeslaSLNag`, `core/tesla_nag.h`)

- The MCU runs the selected mode independently of host traffic. Boot defaults to `FSD_NAG_MODE_OFF`.
  Runtime selection via `0xA6` preserves validated DAS and speed timestamps. The `0xA7` test
  option `arm_while_ap_active` (default 0, RAM only on MCU; host persists toggle in
  `arm_policy.json` until turned off, M3 only) lets arming open the relay while OEM AP/FSD
  is active; forwarding stays unmodified through the 100 ms post-split settle window and until a
  fresh post-settle `0x488` TX reference is observed, and every coop guard and the ISO limiter still
  apply. SL still requires 300 ms of confirmed motion. An idle or paused mode switches immediately.
- When leaving an injecting SL phase, the forwarded torque follows a 320 ms smoothstep from
  the last output to the live source. One unmodified frame ends the release before the next mode.
  A new request updates the destination without restarting the release. All injection guards
  below still apply. Loss of eligibility stops injection immediately.
- **Only the forwarded Bus 0 → Bus 2 copy of `0x370` (`EPAS3S_sysStatus`) is ever rewritten**, and
  only after `fsd_hybrid_on_rx()` has consumed the untouched real `0x370`. Safety, `coop_steering`
  and `ctx->last_epas` always see the genuine driver torque, never the synthetic nag bias.
- `TeslaDisableDriverMonitoring` (`0x3FD`, Bus 1 TX) is **not** implemented; Nag settings never enable Bus 1.
  The optional blind-spot and speed features use only 0x679 and 0x3C2 on Bus 1. Driver monitoring is left entirely to the car.
- Injection gates (all must hold, else the copy is forwarded bit-exact): real `handsOnLevel == 0`,
  `0x39B` fresh within 1.5 s (HW4 is 2 Hz) with `DAS_autopilotState` active, and
  `DAS_handsOnRequired ∈ {2, 3, 4}`. SL additionally pauses at standstill / stale speed.
- M2a pass-through images (`FSD_ALLOW_M3_COOP == 0`) reject any `nag_mode != 0` commit or runtime selection with
  `DISABLED_IN_ROUTE1`, exactly like `enabled != 0`.

## 4. Failure Modes & Mitigations (FMEA)

| Failure Mode | Detection | Immediate Action |
| :--- | :--- | :--- |
| MCU hang / clock stall / power loss | STM32 IWDG / power rail drop | Hardware relay de-energizes -> mechanical direct wire pass-through |
| Single corrupt `0x370` or `0x488` frame | Checksum / QF / counter check | Reject that sample only (no fault); `0x488` passed unmodified and coop latches re-entry until deadzone release; `>= 5` net bad frames / counters (leaky bucket, `-1` per valid in-sequence frame) -> `FAULT_BYPASS` (`RX_INVALID`) |
| Recoverable fault (`RX_TIMEOUT`, `RX_INVALID`, `SPEED_MISMATCH`, `FWD_TX_FAILURE`, or passthrough `OEM_AP_FAULT`/`EPAS_FAULT`) | 10 Hz supervisor + RX vehicle-fault latch | Read-only `FAULT_BYPASS` while faulting; after 3 s continuously healthy in drive -> `ARMING_WAIT` -> re-arm (no Park needed); capped at 3 consecutive auto-recoveries (resets after 30 s fault-free intercept or key-off) |
| Fatal / coop-induced fault (`LIMITER_VIOLATION`, `RELAY_MALFUNCTION`, `INVALID_CONFIG`, or `EPAS_FAULT`/`OEM_AP_FAULT` raised during active coop) | Limiter / relay readback / config CRC / coop fault latch | Latched `FAULT_BYPASS` until validated ignition-off (`INVALID_CONFIG`: valid config upload) |
| Speed sensor divergence (`DI` vs `ESP`) | Speed difference over 2.0 m/s (see dual speed check above) | Immediate `FAULT_BYPASS` (relay closed to OEM direct) |
| Sudden large `θ_fsd` jump during `COOP_ACTIVE` | `steer_angle_cmd_checks_vm` + `MAX_ANGLE_RATE = 5°/20ms` | Output clamped & anti-windup applied; if base OEM frame itself exits active state -> immediate `PASSTHROUGH` |
| FSD computer rejects `internalSAS` vs `θ_fsd` delta (M3 empirical check) | `DAS_autopilotState` transitions to `8/9` (`ABORTING`/`ABORTED`) | `hybrid_fsm` immediately exits `COOP_ACTIVE` -> `PASSTHROUGH`; 845 `fsd-monitor` logs full trace for M4 analysis |
| 845 attempts `pandad` hijack or CAN injection while driving | `core/host_gate.h` permanent block | Command rejected with `FSD_HOST_ERR_DISABLED_IN_ROUTE1`, counter incremented in telemetry, Panda unaffected |
| 845 stops draining SPI/USB telemetry buffer | Ring buffer full check | Oldest/new host telemetry dropped silently, `host_rx_overflow++`, CAN forwarding unaffected |
