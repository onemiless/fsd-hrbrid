# fsd-hybrid M2a / M3 firmware ↔ host protocol (v1)

This is the binary contract between the Panda STM32 firmware (`firmware/`) and the C3/C3X
Snapdragon 845 host (`host/`, M2b). Source of truth: `firmware/app/hybrid_bridge.h`,
`firmware/app/can_wire.h`, `core/telemetry.h`, `core/config.h`. Every multi-byte field is
little-endian. Every CRC32 is IEEE 802.3 / zlib (`fsd_crc32`, poly `0xEDB88320`, init and
final XOR `0xFFFFFFFF`) over all bytes that come before the `crc32` field.

## 1. Isolation rules (what the host can never do)

- The host has **no CAN TX path**. USB EP3 and SPI endpoint 3 writes are accepted at the
  transport level and then dropped. Each write counts one rejection
  (`host_stats.rejected_cnt`, gate result `FSD_HOST_ERR_DISABLED_IN_ROUTE1`).
- The host cannot drive the relay, set an arbitrary hybrid state, change CAN bitrate or mode,
  enter power save, or disable any check. There is **no heartbeat**: 845 silence, crash or
  disconnect has zero effect on CAN forwarding, the relay or faults.
- Full config writes (`0xA4` and `0xA5`) require validated ignition-off and standstill,
  or fresh Park, standstill and idle OEM controls. Status bit 4 describes only this gate.
- Reset and DFU return `1` during `COOP_ACTIVE` or `COOP_RETURNING`. They are available
  in `BOOT_BYPASS` without CAN evidence, `ARMING_WAIT`, `PASSTHROUGH` and `FAULT_BYPASS`.
  Acceptance does not establish that the vehicle is stationary.
- Runtime selections (`0xA6`, `0xA7`) are available in every state. Black M3.4.8+ also persists the user settings described below.
  Reset restores build defaults. M3 may boot with coop enabled via `FSD_DEFAULT_COOP_ENABLED`.
- **M2a pass-through lock:** M2a images are built with `FSD_ALLOW_M3_COOP=0` (the
  `firmware/Makefile` default). `0xA5` then rejects any staged config with `enabled != 0`
  **or** `nag_mode != 0` with `2` (DISABLED_IN_ROUTE1, counted), even when parked, so an
  M2a image can never arm cooperative steering or the Tesla hands-on nag. Only an M3 build
  (`make FSD_ALLOW_M3_COOP=1`) accepts either. The same lock applies to `0xA6` requests, to
  `arm_while_ap_active != 0` in `0xA5`, and to `0xA7` with `p1 = 1`.

`FsdHostGateResult` (1 byte): `0` OK, `1` LOCKED_DRIVING, `2` DISABLED_IN_ROUTE1,
`3` UNKNOWN_CMD (also used for an invalid argument or a config that fails validation).

## 2. Transports

| Board | MCU | Host link |
|---|---|---|
| Comma 3 "Dos" (`hw_type` 6) | STM32F413, bxCAN | internal USB |
| Comma 3X "Tres" (`hw_type` 9) | STM32H725, FDCAN | internal SPI and USB |

### USB (VID `0x3801`, PID `0xDDCC`)

| Endpoint | Direction | Use |
|---|---|---|
| EP0 | control | Vendor requests (§4). Setup packet: `bRequest` = request, `wValue` = param1, `wIndex` = param2, `wLength` = max reply length. Use device-to-host for every request; replies are at most 64 bytes. |
| EP1 | bulk IN | CAN mirror stream (§3). |
| EP2 | bulk OUT | Ignored. |
| EP3 | bulk OUT | Host CAN TX: always rejected (§1). |

### SPI (Tres)

Each request is one transfer. Repeat it until the first byte you read back is `0x3C`
(SLAVE_READY).

- MOSI: `endpoint u8, id u32, tx_len u16, rx_len u16, data[tx_len], crc32 u32`
- MISO: `status u8 (0xC3 ACK / 0x5A NACK), id u32, len u16, data[len], crc32 u32`

The CRC covers all preceding bytes of the same frame.

**Reply cache.** The firmware remembers the last request it handled as the pair
(`id`, request `crc32`). A transfer whose `id` **and** request CRC both match is a
retransmission: the cached MISO response is sent again byte for byte and the endpoint
handler does not run again (no second telemetry pop, no second `0xD1` / `0xD8`). The same
`id` with a different CRC, or a new `id`, is a new request. Use a fresh random `id` for every
new request and keep it for its retries. A transfer with a bad CRC is dropped and counted.

**Bounds.** `rx_len` must be ≥ 11 and ≤ 4096. One CAN mirror read (`0x01`) returns at most
1024 data bytes **and** at most 64 packets (`COMMS_CAN_READ_MAX_PKTS`, bounding even 0-DLC
6-byte frames), even if `rx_len` allows more; read again for the rest. Worst-case CAN ISR
latency under sustained SPI/USB traffic must be measured on target hardware before M3.

USB and SPI keep separate per-transport state: the CAN mirror partial-record buffer (§3)
and the `0xA0` telemetry staging buffer. Using both links at once never splices records.

| Endpoint | Use |
|---|---|
| `0x00` | Control. `data` = packed `{request u8, param1 u16, param2 u16, length u16}` (7 bytes). The reply data is the §4 reply. |
| `0x01` / `0x81` | CAN mirror read (§3), up to `min(rx_len - 11, 1024)` bytes. |
| `0x02` | Ignored. |
| `0x03` | Host CAN TX: always rejected. |
| `0xF0` | Info: `uid[12], hw_type u8, 0xCC`. |

## 3. CAN mirror stream (EP1 / SPI endpoint 1)

The stream is a sequence of concatenated `CANPacket_t` wire records. Each record is
`6 + len` bytes, and a record may span transfer boundaries. Request `0xC0` resets the
firmware's partial-record reassembly state of the transport it arrives on (USB and SPI
each have their own); send it once on every new connection.

```
byte 0     : DLC[7:4] | bus[3:1] | fd[0]
bytes 1..4 : u32 LE = (addr << 3) | (extended << 2) | (returned << 1) | rejected
byte 5     : checksum, chosen so the XOR of bytes 0..(5+len) is 0
bytes 6..  : payload, len = dlc_to_len[DLC] = {0..8,12,16,20,24,32,48,64}
```

- Every received frame (bus 0, 1, 2) is mirrored as received (`returned = 0`), before
  any modification.
- A frame that the firmware **modified** before forwarding (cooperative 0x488, M3+
  only) is mirrored a second time upon successful TX **enqueue** (`returned = 1`, `bus` =
  destination bus, payload = exact bytes queued). This is a **queued-for-TX** record, not a
  hardware wire-ACK confirmation. Unmodified forwards produce no receipt.
- Hardware wire TX completion is tracked separately (`can_tx_done_cnt[]` via bxCAN `TXOK0` /
  FDCAN empty-FIFO completion). If enqueue fails, `FSD_GUARD_FWD_TX_FAILED` (21, `dest_bus = -1`)
  is emitted; if an in-flight `0x488` is canceled by a subsequent relay drop,
  `FSD_GUARD_FWD_TX_ABORTED` (22, `dest_bus = -1`) is emitted so offline analysis distinguishes
  queued, completed, aborted, and dropped frames.
- The mirror queue never blocks CAN. On overflow, frames are dropped and counted in
  `FsdFwStatusV1.rx_overflow_cnt`.
- Bus numbers are logical: `0` = vehicle party side (EPAS/DI/ESP), `1` = aux,
  `2` = OEM Autopilot side. The firmware corrects for harness orientation.
- Remote (RTR) frames are mirrored with zero payload bytes (`len` from the DLC). They are
  forwarded as RTR while split and never decoded by `core/`. Classic frames received with
  DLC 9..15 carry 8 bytes and are mirrored / forwarded with DLC 8.
- CAN-FD frames keep their own BRS bit when forwarded (not a sticky per-bus setting).

## 4. Control requests

`p1` = param1 (`wValue`), `p2` = param2 (`wIndex`). "gate" = a 1-byte
`FsdHostGateResult` reply. An unknown request returns an empty reply.

| Req | Name | Params | Reply |
|---|---|---|---|
| `0xA0` | Telemetry read | `p1=0`: pop the next `FsdTelemetryV1` into this transport's staging buffer. `p1=1`: read the rest of the staged record. | `p1=0`: bytes `[0..63]`, or 0 bytes if the ring is empty (this also clears the staging buffer). `p1=1`: bytes `[64..91]` (28 B), or 0 bytes if nothing is staged. Re-reading `p1=1` returns the same bytes. |
| `0xA1` | Steering event pop | – | `FsdSteerEventV1` (36 B), or 0 bytes if the ring is empty. |
| `0xA2` | Status | – | `FsdFwStatusV1` (64 B). |
| `0xA3` | Active config read | `p1` = chunk index | `FsdHybridConfig` bytes `[64*p1 ..]`: chunk 0 = 64 B, chunk 1 = 32 B, chunk ≥ 2 = 0 B. |
| `0xA4` | Config stage word | `p1` = **byte offset** (even, `p1+2 ≤ 96`), `p2` = u16 value | gate. Writes `p2` (LE) into the staging buffer. A bad offset returns `3`. Locked returns `1` and stages nothing. |
| `0xA5` | Config commit | – | gate. On M2a builds, a staged config with `enabled != 0` **or** `nag_mode != 0` returns `2` (§1). Otherwise runs `fsd_hybrid_update_config_from_host(staged)`. A bad magic, version, CRC or range returns `3`. The staging buffer then resets to the active config. |
| `0xA6` | Set runtime modes | `p1` = coop (0 off, 1 on), `p2` = nag (0 off, 1 KillNag, 2 SLNag). Either may be `0xFF` to leave unchanged. | One byte. Invalid 16-bit fields return `3`. M2a rejects enabling either feature with `2`. Success returns `0`, reseals the active config and replaces any partial staging buffer. |
| `0xA7` | Set arm policy (test) | `p1` = 0 arm only while OEM idle (default), 1 arm while AP/FSD is active, `0xFF` unchanged. `p2` must be 0 or `0xFF`. | One byte. Invalid 16-bit fields return `3`. M2a rejects `p1 = 1` with `2`. Success returns `0`, reseals the active config and replaces any partial staging buffer. |
| `0xA8` | Microsecond timer | – | u32 LE (free-running TIM2, wraps every ~71.6 min). |
| `0xB1` | Set fan power | `p1` = percent, clamped to 0..100 | gate (always `0`). |
| `0xB2` | Fan RPM | – | u16 LE. |
| `0xC0` | Reset mirror reassembly | – | 0 bytes. Resets this transport only. Queued frames are kept. |
| `0xC1` | Hardware type | – | u8: 6 = Dos, 9 = Tres. |
| `0xC2` | CAN health | `p1` = bus (< 3) | Panda `can_health_t` (64 B, packed), or 0 bytes. A snapshot the CAN ISRs maintain (error fields refresh on CAN error interrupts); the request never reads controller registers, so it cannot clear FDCAN `LEC`/`DLEC`. |
| `0xC3` | MCU UID | – | 12 B. |
| `0xD1` | Enter bootloader | `p1=0`: ST ROM DFU. `p1=1`: Panda bootstub softloader. | gate (`3` if `p1 > 1`). On `0`, the firmware replies first. Execution waits for the next 100 ms tick. Coop entry or a failed tick recheck cancels the request and increments `maint_cancel_cnt` and `rejected_cnt`. |
| `0xD6` | Firmware version | – | ASCII `fsd-hybrid-m3.3.4`, `fsd-hybrid-m2a` or `fsd-hybrid-m2a-listen`, no NUL. |
| `0xD8` | MCU reset | – | gate. On `0`, the next tick rechecks for coop intervention as for `0xD1`. |
| `0xF1` | Clear queue | `p1=0xFFFF`: clear the CAN mirror RX queue. | gate `0`. Any other `p1` (TX queue clear) returns `2` and is counted. |
| `0xF3` | 845 alive ping | – | 0 bytes. Only tells bootkick that the SOM is up. |
| `0xD3` / `0xD4` | Panda firmware signature read | – | Not supported: empty reply. Check images offline with `firmware/tools/verify_signed.py` (§7). |
| `0xC5 0xDB 0xDC 0xDE 0xDF 0xE5 0xE7 0xE9 0xEA 0xF8` | Panda debug relay, OBD mux, safety mode, bitrate, alt experience, loopback, power save, TX whitelist ×2, disable heartbeat | any | gate `2`, counted in `rejected_cnt`. |

### Optional Vehicle CAN functions (M3 3.3.0)

`0xA9` returns flags (bit 0 ambient, bit 1 automatic cruise adjustment) and 29 signed
offset bytes indexed by fused limit 5 through 145 km/h. 127 means no rule. To replace
a profile, begin with `0xAA(0,0)`, stage each `0xAA(limit, signed offset)`, then issue
`0xAB(flags,0)`. Each write returns the existing one-byte gate code. Invalid rows
invalidate the transaction. USB and SPI have independent staging areas. Only parked
maintenance or a disconnected harness with initialized CAN permits enabling or
changing a profile. Disabling with an unchanged table remains possible in motion.
From m3.3.3 the touchscreen saves requested switches even while the parked gate is
closed. The host flushes assist.json and its directory, and compares the Panda readback
before reporting sync. A saved request is not permission to activate while driving.

Both functions default off. Starting with 3.3.2, the supervisor checks for enabled
features and recent Vehicle traffic throughout the relay split, including after a
late host sync. Bus 1 transitions out of silent mode across supervisor ticks without
busy-waiting. Five unsuccessful polls inhibit the optional functions until the next
split, without changing party forwarding. Status bits 11/12/13 indicate Vehicle bus ready,
initialization/cancellation failure and wheel control paused respectively. New Bus 1
traffic uses one-shot transmission and never becomes a party forward. A Bus 1
failure does not request a shared CAN reset or release the relay. Only controllers
CAN1 and CAN3 are required for party forwarding. The optional controller CAN2
(logical bus 1) can suppress optional functions independently. A failed cancellation
inhibits new events without waiting in the control request handler.

* Ambient uses a fresh 7-byte 0x679 template and fresh 0x39B blind-spot status.
  Left/right/both, at most 10 Hz for 15 s. Default RGB is #FF0000, day/night
  brightness defaults to 100/30 percent (40/10 on standalone Black M3). From 3.3.1, `0xA9(1,0)` returns the original
  30 bytes followed by day, night, R, G and B (one byte each). Stage these fields
  with `0xAA(0x100..0x104, value)` inside the same transaction as the offset table.
  Brightness must be 0..100 in steps of 5. Color channels are 0..255. Omitted
  fields retain their current values. The parked gate applies to style changes too.
* Speed uses the **vehicle fused limit**, not a separate map feed. Only explicitly
  configured limits match. Both limits and offsets use 5 km/h increments, offsets
  range from -30 to +30 and targets from 5 to 145. Only an active metric cruise
  session with fresh ACTIVE_FSD (state 6) in passthrough, cooperative steering or return may issue one 0x3C2 switch event from a fresh idle template.
  Send within 20 ms of a native mux-1 idle frame. Set the right scroll count
  (byte 3, bits 0–5) to +5 for a deficit of at least 5 km/h or +1 for 1 to <5 km/h.
  Leave the tilt switches unchanged. Never request a decrease.
  Space requests at least 500 ms apart. Recompute the gap from the latest valid
  0x286 setting. If unchanged, require a new sample timestamped at least 1.2 s
  after transmission before another request. Timeout alone never authorizes a send.
  Only the two observed idle layouts (29 55 00 00 00 00 00 80/40) qualify.
  A right wheel tilt, press or scroll pauses control until cruise exits.
  This feature never rewrites longitudinal control frame 0x2B9.

### Black M3.4.8 standalone settings

USB request `0xAC(0,0)` returns a byte. 0 means committed, 1 means waiting to save and 2 means a storage error. `0xAD(0x5253,0)` restores user defaults and returns a gate result. Check 0xAC after a successful change. Writes require initialized CAN, boot bypass, released relay, no drive ignition and either no harness, maintenance unlock or confirmed fresh ignition-off. Changes during driving take effect in RAM until these conditions hold.

FSD1 stores enabled, nag mode, assist flags, 29 offsets and five lamp bytes in that order. The latest committed CRC-valid copy wins. Touch and host edits share the save path. Black signed images must be smaller than 114688 bytes so normal upgrades never erase sectors 5 or 6.

### Runtime selections (M3 `fsd-hybrid-m3.3.4`)

`0xA6` applies both fields atomically. Read `0xA2` bits 3, 8 and 9 for the selected modes.
`0xA7` sets `arm_while_ap_active` (bit 10). With 1, `ARMING_WAIT` opens the relay after the
healthy window even while OEM TACC/AP/FSD is active, to test whether direct engagement drops
FSD. Forwarding remains unmodified through the 100 ms post-split settle window and until a
fresh post-settle `0x488` TX reference is observed. It never drops a relay that is already armed;
it only changes the next arming. On the MCU `0xA7` is RAM-only. Black M3.4.8+ retains `0xA6` across resets. On other boards
the host `monitor_daemon` persists user toggles in `coop_control.json`, `nag_control.json`, and
`arm_policy.json` and re-applies them across reconnects/drives until turned off. Older firmware
without `0xA7` returns 0 bytes; `monitor_daemon` locks the toggle per connection (`FW OLD`).
These flags change immediately. Disabling active coop starts a bounded return to OEM steering.
Leaving an injecting SLNag starts a 320 ms release to live OEM torque while its guards hold.
A successful request discards any staged full config, so restart an interrupted upload.

### Config upload sequence (parked only)

1. Build the `FsdHybridConfig` (96 B), set `magic` / `version` (2), and compute `crc32` over
   bytes `[0..91]`.
2. For `off = 0, 2, … 94`, send `0xA4` with `p1 = off` and `p2 = cfg[off] | cfg[off+1] << 8`.
   Each reply must be `0`.
3. Send `0xA5`. Reply `0` means the config is active. Verify it with `0xA3` chunks 0 and 1.

## 5. Record layouts

### `FsdFwStatusV1` (64 B, magic `0x4657` "FW", version 1)

| Off | Type | Field |
|---|---|---|
| 0 | u16 | magic `0x4657` |
| 2 | u8 | version `1` |
| 3 | u8 | hw_type (6 / 9) |
| 4 | u8 | state (`FsdHybridState`: 0 BOOT_BYPASS, 1 ARMING_WAIT, 2 PASSTHROUGH, 3 COOP_ACTIVE, 4 COOP_RETURNING, 5 FAULT_BYPASS) |
| 5 | u8 | steer_proto (0 unknown, 1 legacy 2-bit, 2 FSD14 2-bit, 3 three-bit) |
| 6 | u8 | harness_status (0 NC, 1 normal, 2 flipped) |
| 7 | u8 | relay_driven: the commanded relay coil state. Panda hardware has no relay-contact feedback pin, so this is **not** an electrical readback (see §6). |
| 8 | u32 | fault_mask (`FsdFaultBits`: bit0 RX_INVALID, 1 RX_TIMEOUT, 2 SPEED_MISMATCH, 3 OEM_AP_FAULT, 4 EPAS_FAULT, 5 LIMITER_VIOLATION, 6 RELAY_MALFUNCTION, 7 INVALID_CONFIG, 8 FWD_TX_FAILURE) |
| 12 | u16 | flags: bit0 relay engaged, 1 harness ready (harness present **and** CAN1 + CAN3 initialized), 2 ignition drive, 3 coop enabled (`cfg.enabled`), 4 maintenance unlocked, 5 host ping this second, 6 telemetry staged, 7 relay malfunction seen since boot, 8 nag KILL (`cfg.nag_mode == 1`), 9 nag SL (`cfg.nag_mode == 2`), 10 arm while AP active (`cfg.arm_while_ap_active == 1`) |
| 14 | u16 | voltage_mv |
| 16 | u32 | uptime_s |
| 20 | u32 | rx_overflow_cnt (mirror drops) |
| 24 | u32 | tx_overflow_cnt (forward TX enqueue failures; each latches FWD_TX_FAILURE) |
| 28 | u16 | telem_overflow_cnt (low 16 bits, wraps) |
| 30 | u16 | steer_evt_overflow_cnt (low 16 bits, wraps) |
| 32 | u16 | host_rejected_cnt (low 16 bits, wraps) |
| 34 | u16 | M3.2 can_init_diag: bits 0..2 last complete retry success mask (physical CAN1..3), bit 3 mask valid, sticky bits 4..7 mode switch failure / TX abort timeout / harness change / initial CAN failure, high byte completed retry rounds mod 256. Earlier firmware returns 0. |
| 36 | u32[3] | can_rx_cnt per bus |
| 48 | u32[3] | can_fwd_cnt per **source** bus |
| 60 | u32 | crc32 over `[0..59]` |

### `FsdTelemetryV1` (92 B, magic `0x4654` "FT", version 2, emitted at 10 Hz, ring of 16)

| Off | Type | Field |
|---|---|---|
| 0 | u16 | magic |
| 2 | u8 | version |
| 3 | u8 | state |
| 4 | u32 | seq |
| 8 | u32 | ts_us |
| 12 | u32 | fault_mask |
| 16 | u16 | flags (`FSD_TFLAG_*`, see `core/telemetry.h`) |
| 18 | u8 | steer_proto |
| 19 | u8 | steer_ctrl_type |
| 20 | f32 ×5 | fsd_angle_deg, out_angle_deg, override_angle_deg, meas_angle_deg, driver_torque_nm |
| 40 | f32 ×5 | v_ego_mps, v_esp_mps, das_set_speed_kph, das_accel_min_mps2, das_accel_max_mps2 |
| 60 | u8 ×12 | das_autopilot_state, das_alc_state, das_hands_on_state, das_acc_state, das_aeb_event, epas_hands_on_level, epas_eac_status, epas_eac_error, gear, blinkers, blindspot, fused_speed_limit_kph |
| 72 | u16 | voltage_mv |
| 74 | u8 | accel_pedal_pos_pct (255 = SNA) |
| 75 | u8 | speed_units_kph |
| 76 | u32 | rx_invalid_cnt |
| 80 | u32 | host_rejected_cnt |
| 84 | u32 | host_overflow_cnt |
| 88 | u32 | crc32 over `[0..87]` |

### `FsdSteerEventV1` (36 B, magic `0x4653` "FS", version 1, one per 0x488 forwarded while split, ring of 64)

| Off | Type | Field |
|---|---|---|
| 0 | u16 | magic |
| 2 | u8 | version |
| 3 | u8 | state |
| 4 | u32 | seq |
| 8 | u32 | ts_us |
| 12 | u8 | counter |
| 13 | u8 | guard_reason (`FsdGuardReason`) |
| 14 | i8 | dest_bus (-1 = dropped) |
| 15 | u8 | modified |
| 16 | u8 | steer_proto |
| 17 | u8 | ctrl_type |
| 18 | u16 | steer_diag (M3.1): bit 15 valid, bits 0/1/2 offset cap / ISO clamp / final integer clamp, bits 4–5 sampled EPAS hands-on level. Older images return zero. |
| 20 | i16 ×5 | orig_angle_01deg, out_angle_01deg, override_01deg, meas_angle_01deg, driver_torque_cnm (physical, left-positive) |
| 30 | u16 | v_ego_cms |
| 32 | u32 | crc32 over `[0..31]` |

### `FsdHybridConfig` (96 B, magic `0x46534448` "FSDH", version 2)

| Off | Type | Field |
|---|---|---|
| 0 | u32 | magic |
| 4 | u16 | version |
| 6 | u8 | enabled (0 = M2 pass-through) |
| 7 | u8 | force_steering_proto |
| 8 | f32 ×8 | deadzone_nm, coop_max_torque_nm, disengage_torque_nm, coop_max_lat_accel_mps2, slew_gain_away_deg_s_nm, slew_gain_center_deg_s_nm, min_return_rate_deg_s, return_snap_deg |
| 40 | f32[5] | override_cap_speeds_mps |
| 60 | f32[5] | override_cap_deg |
| 80 | u32 | max_intervention_ms |
| 84 | u32 | arming_healthy_ms |
| 88 | u8 | nag_mode (`FsdNagMode`: 0 OFF, 1 KILL, 2 SL; see `core/tesla_nag.h`) |
| 89 | u8 | arm_while_ap_active (0 wait for OEM idle, 1 test: arm while AP/FSD active) |
| 90 | u8[2] | nag_reserved (must be 0) |
| 92 | u32 | crc32 over `[0..91]` |

Valid ranges are enforced by `fsd_config_validate()` in `core/config.h`.

## 6. Firmware timing and failsafes (host-visible behaviour)

- **10 Hz supervisor** (exactly 100 ms timer): runs `fsd_hybrid_tick_10hz`, syncs the
  relay, checks relay readback and emits telemetry. A 1 Hz decimation of it runs
  `uptime_s`, bootkick and the LEDs.
- **Relay release in the RX ISR:** when a received frame makes the FSM leave the
  intercept states (EPAS fault, OEM AP fault, speed mismatch, limiter violation, relay
  malfunction), the CAN RX ISR releases the relay at once. It does not wait for the tick.
- **TX cancel on every release:** every intercept → bypass transition (RX ISR, tick, fault,
  harness change) clears all forward TX queues and aborts the pending hardware TX mailboxes
  (bxCAN `ABRQ0..2`, FDCAN `TXBCR`). Only a frame already on the wire can still complete.
- **DOS relay engagement:** Command the relay, clear both logical forward queues and
  reinitialize CAN1 and CAN3 with bus 1 still silent. Forwarding starts only after both
  succeed. Failure releases the relay and requests silent recovery. The 100 ms
  relay check window does not delay forwarding.
- **DOS bxCAN:** An RX-only warning leaves automatic retransmission enabled. With a
  pending forward, TEC >= 96 or bus-off triggers protective
  bypass. A relay-release abort without TXOK, TERR or ALST is neither a successful
  transmission nor a new TX loss. Other unsuccessful mailbox completions still fault
  while the relay is engaged.
- **Forward enqueue failure:** if a forward cannot be queued, the firmware latches
  `FSD_FAULT_FWD_TX_FAILURE` (FAULT_BYPASS), releases the relay, cancels pending TX, drops
  core's TX reference and emits no TX receipt. On Dos (bxCAN) only a forwarded bus (0 or 2)
  mailbox failure counts, and a pending mailbox is aborted only at bus-off or TEC >= 96, so
  receive errors alone (EWGF/EPVF from REC) leave automatic retransmission running.
- **Fault recovery:** a single bad checksum / QF frame only rejects that sample (coop falls
  back to unmodified pass-through and latches re-entry until the driver releases into the
  deadzone); counter tracking resyncs after checksum loss without double-charging the expected
  skip. `RX_TIMEOUT` is raised when `last_ts_us` (last valid sample) exceeds a slot's deadline
  (2 s for 2 Hz `0x39B`, 1 s for the other 7 critical slots, so sustained invalid frames also
  expire); `RX_INVALID` is raised after 5 net bad frames or counter errors (each valid
  in-sequence frame decrements the counter by 1). Every fault except `LIMITER_VIOLATION`,
  `RELAY_MALFUNCTION`, `INVALID_CONFIG`, and any `EPAS_FAULT`/`OEM_AP_FAULT` raised during
  active coop clears on its own after 3 s of continuously healthy streams and cleared vehicle
  faults (including transient faults between ticks) while in drive, then re-arms through
  `ARMING_WAIT`. Consecutive auto-recoveries are capped at 3 (reset after 30 s of fault-free
  intercept or validated ignition-off) to prevent relay chattering on persistent TX-only
  failures. After entering intercept, forwarding remains unmodified through the 100 ms
  relay-settling window and until a fresh post-settle `0x488` TX reference is observed. Those
  non-recoverable faults stay latched until validated ignition-off (`INVALID_CONFIG`: a valid
  config upload).
- **Relay malfunction:** the firmware latches `FSD_FAULT_RELAY_MALFUNCTION` when
  1. the OEM 0x488 (standard ID) is received on bus 0 after the 100 ms settle window
     following the relay split (the window is latched closed, so a 71.6 min
     microsecond-timer wrap never reopens it), or
  2. the harness driver no longer drives the relay coil it was told to drive.
  Panda hardware has no relay-contact feedback pin: `relay_driven` reflects the driver's
  command only. A welded or stuck relay is detected by case 1, the physical observation
  of the OEM 0x488 on bus 0 after the split.
- **CAN readiness:** interception is prohibited until CAN1 and CAN3 (logical bus 0 / 2 in
  either orientation) initialized cleanly. On a harness orientation change, the firmware
  forces physical bypass, then re-initializes one CAN controller per 10 Hz tick (each wait
  bounded at ~20 ms) so the IWDG keeps being kicked. It retries until both succeed.
- **Interrupts:** every IRQ has the same explicit NVIC priority, so handlers never preempt
  each other. SPI work per transfer is bounded (§2).
- **Hardware IWDG:** about 500 ms (LSI/32, reload 500), kicked only by the 10 Hz tick.
  Any hang resets the MCU, and the relay falls back to OEM pass-through.
- **Harness orientation:** detected only while the relay is not driven.
- **Fan:** set with `0xB1`. If the host sends no `0xB1` for 5 s, the firmware falls back
  to 30 % while the SOM GPIO is high, otherwise 0 %. Resend `0xB1` at least every 5 s
  to keep control.
- **Bootkick:** kicks the SOM on an ignition rising edge or on harness insertion. It
  stops once an `0xF3` ping arrives within a 1 s window.

## 7. Signed images (Panda bootstub)

`make -C firmware` builds `build/fsd_hybrid_{dos_f4,tres_h7}.bin` and the bootstub-signed
`.bin.signed` (`SETLEN=1 tools/sign.py`, vendored from Comma panda, MIT):

- word 0: total signed length `len` (replaces the vector table's initial SP; the bootstub
  checks `8 ≤ len ≤ 0x1000000 - 0x4000 - 4 - 128`);
- word 1: `Reset_Handler` (Thumb address inside the image), which the bootstub jumps to;
- bytes `[len-8 .. len)`: `"VERS"` + u32 version (2, bootstub minimum 2);
- bytes `[len .. len+128)`: RSA-1024 PKCS#1 v1.5 signature of SHA-1 over bytes `[4 .. len)`.

The default key is Comma's public **debug** key (`firmware/tools/certs/debug`), accepted
only by `ALLOW_DEBUG` bootstubs, for dev bringup. Sign release images with
`make CERT=/path/to/release/key`. `tools/check.sh` runs `firmware/tools/verify_signed.py`
on both images, which re-checks every bootstub rule above and the RSA signature against
`certs/debug.pub`. App bases: Dos `0x08004000`, Tres `0x08020000`.
