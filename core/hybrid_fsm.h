#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "core/can_packet.h"
#include "core/config.h"
#include "core/coop_steering.h"
#include "core/host_gate.h"
#include "core/safety_limits.h"
#include "core/telemetry.h"
#include "core/tesla_can.h"
#include "core/tesla_nag.h"

typedef enum {
  HYBRID_STATE_BOOT_BYPASS = 0U,
  HYBRID_STATE_ARMING_WAIT = 1U,
  HYBRID_STATE_PASSTHROUGH = 2U,
  HYBRID_STATE_COOP_ACTIVE = 3U,
  HYBRID_STATE_COOP_RETURNING = 4U,
  HYBRID_STATE_FAULT_BYPASS = 5U
} FsdHybridState;

typedef enum {
  FSD_FAULT_NONE              = 0U,
  FSD_FAULT_RX_INVALID        = (1U << 0),
  FSD_FAULT_RX_TIMEOUT        = (1U << 1),
  FSD_FAULT_SPEED_MISMATCH    = (1U << 2),
  FSD_FAULT_OEM_AP_FAULT      = (1U << 3),
  FSD_FAULT_EPAS_FAULT        = (1U << 4),
  FSD_FAULT_LIMITER_VIOLATION = (1U << 5),
  FSD_FAULT_RELAY_MALFUNCTION = (1U << 6),
  FSD_FAULT_INVALID_CONFIG    = (1U << 7),
  FSD_FAULT_FWD_TX_FAILURE    = (1U << 8)  /* Firmware could not enqueue a split-relay forward */
} FsdFaultBits;

/* Never auto-recovered while driving: cleared only by validated ignition-off (or a valid config upload) */
#define FSD_FAULT_FATAL_MASK \
  ((uint32_t)FSD_FAULT_LIMITER_VIOLATION | (uint32_t)FSD_FAULT_RELAY_MALFUNCTION | (uint32_t)FSD_FAULT_INVALID_CONFIG)
/* Every other fault clears after this long continuously healthy in FAULT_BYPASS, then re-arms */
#define FSD_FAULT_RECOVERY_HEALTHY_MS 3000U
/* Cap consecutive auto-recoveries to prevent relay chattering on persistent TX-only failures */
#define FSD_FAULT_MAX_AUTO_RECOVERIES 3U
/* Fault-free intercept duration that resets the consecutive auto-recovery counter */
#define FSD_FAULT_RECOVERY_RESET_MS   30000U
/* Matches firmware FSD_FW_RELAY_SETTLE_US: forward unmodified until relay settle & fresh TX ref */
#define FSD_RELAY_SETTLE_US           100000U

typedef struct {
  FsdHybridConfig cfg;
  FsdSafetyMonitor safety;
  FsdCoopState coop;
  FsdTelemetryRing telem_ring;
  FsdSteerEventRing steer_ring;
  FsdHostGateStats host_stats;

  FsdHybridState state;
  uint32_t fault_mask;
  FsdSteerProtocol steer_proto;
  bool seen_3bit_marker;

  /* Timing & arming state */
  bool harness_ready;
  bool ignition_drive;
  uint32_t ignition_last_ts_us;
  uint8_t lv_power_counter_last;
  bool lv_power_seen;
  bool lv_power_valid;          /* Checksum + consecutive-counter validated 0x221 received */
  uint32_t lv_power_last_ts_us;
  bool ignition_off_confirmed;  /* Last validated 0x221 reported drive_active == false */
  bool healthy_window_active;
  uint32_t healthy_since_us;
  bool vehicle_fault_seen;      /* Latched on any EPAS/AP fault RX between 10 Hz supervisor ticks */
  bool nonrecoverable_fault;    /* Set if EPAS/AP fault occurred while coop was actively modifying */
  bool intercept_settled;       /* Latched once FSD_RELAY_SETTLE_US elapsed after entering intercept */
  bool intercept_stable_reset;  /* Latched once FSD_FAULT_RECOVERY_RESET_MS elapsed in intercept */
  uint32_t intercept_start_us;
  uint8_t auto_recovery_cnt;    /* Consecutive auto-recoveries without a stable intercept or key-off */
  uint16_t voltage_mv;

  /* Latest decoded vehicle & ADAS state */
  FsdSteeringControlMsg last_steer_ctrl;
  FsdEpasStatusMsg last_epas;
  FsdDasControlMsg last_das_ctrl;
  FsdDasStatusMsg last_das_status;
  FsdDiSpeedMsg last_di_speed;
  FsdEspBMsg last_esp_b;
  FsdEspStatusMsg last_esp_status;
  FsdDiStateMsg last_di_state;
  FsdDiSystemStatusMsg last_di_sys;
  FsdUiWarningMsg last_ui_warn;

  bool gear_fresh;
  bool rolling_from_reverse;
  uint32_t reverse_exit_us;
  uint32_t gear_last_ts_us;
  bool summon_active;
  bool summon_prev;
  bool cruise_enabled_prev;
  bool autopark_active;
  bool aeb_active;
  bool force_return_latch;
  bool disengage_reentry_latch; /* Brake / hard driver override: no re-entry until released */
  FsdGuardReason pending_exit_guard; /* Async RX exit or ongoing Black Panda guard return */
  bool last_0x488_modified;
  float last_out_angle_deg;

  /* What EPAS actually received on the last 0x488 (physical left-positive, 0.1 deg) */
  int32_t last_tx_angle_01deg;
  bool last_tx_angle_valid;
  uint32_t last_tx_ts_us;

  /* Panda-side Tesla hands-on nag (only rewrites the forwarded Bus 0 -> Bus 2 copy of 0x370) */
  bool last_epas_rx_valid;
  FsdTeslaNagState nag;
} FsdHybridContext;

#define FSD_HOST_LV_FRESH_US 1000000U
#define FSD_HOST_GEAR_FRESH_US 1000000U
#define FSD_HOST_ESP_B_FRESH_US 200000U
#define FSD_HIGH_G_WITHDRAW_OEM_FRAC 0.85f
#define FSD_HIGH_G_WITHDRAW_OUT_FRAC 0.95f

static inline bool fsd_hybrid_stock_parking(const FsdHybridContext *ctx) {
  return ctx->summon_active || ctx->autopark_active;
}

static inline bool fsd_hybrid_want_relay_intercept(const FsdHybridContext *ctx) {
  return (ctx->state == HYBRID_STATE_PASSTHROUGH) ||
         (ctx->state == HYBRID_STATE_COOP_ACTIVE) ||
         (ctx->state == HYBRID_STATE_COOP_RETURNING);
}

static inline void fsd_hybrid_enter_fault(FsdHybridContext *ctx, uint32_t fault_bit) {
  const bool coop_active = (ctx->state == HYBRID_STATE_COOP_ACTIVE) ||
                           (ctx->state == HYBRID_STATE_COOP_RETURNING) ||
                           ctx->last_0x488_modified;
  if (coop_active && ((fault_bit & ((uint32_t)FSD_FAULT_EPAS_FAULT | (uint32_t)FSD_FAULT_OEM_AP_FAULT)) != 0U)) {
    ctx->nonrecoverable_fault = true;
  }
  ctx->fault_mask |= fault_bit;
  ctx->state = HYBRID_STATE_FAULT_BYPASS;
  ctx->ignition_off_confirmed = false; /* Clear requires a fresh validated ignition-off frame */
  ctx->healthy_window_active = false;  /* Auto-recovery needs a fresh uninterrupted healthy window */
  ctx->intercept_settled = false;
  ctx->intercept_stable_reset = false;
  ctx->force_return_latch = false;
  ctx->pending_exit_guard = FSD_GUARD_NONE;
  ctx->last_0x488_modified = false;
  fsd_tesla_nag_reset(&ctx->nag);
  fsd_coop_reset(&ctx->coop, ctx->last_epas.sas_deg);
}

static inline void fsd_hybrid_apply_proto_override(FsdHybridContext *ctx) {
  switch (ctx->cfg.force_steering_proto) {
    case FSD_PROTO_OVERRIDE_LEGACY_2BIT:
      ctx->steer_proto = FSD_STEER_PROTO_LEGACY_2BIT;
      break;
    case FSD_PROTO_OVERRIDE_FSD14_2BIT:
      ctx->steer_proto = FSD_STEER_PROTO_FSD14_2BIT;
      break;
    case FSD_PROTO_OVERRIDE_THREE_BIT:
      ctx->steer_proto = FSD_STEER_PROTO_THREE_BIT;
      break;
    default:
      /* AUTO: UNKNOWN until positively fingerprinted; never guess 2-bit */
      ctx->steer_proto = ctx->seen_3bit_marker ? FSD_STEER_PROTO_THREE_BIT : FSD_STEER_PROTO_UNKNOWN;
      break;
  }
}

static inline void fsd_hybrid_init(FsdHybridContext *ctx, const FsdHybridConfig *cfg) {
  memset(ctx, 0, sizeof(*ctx));
  fsd_safety_init(&ctx->safety);
  fsd_telem_ring_init(&ctx->telem_ring);
  fsd_steer_ring_init(&ctx->steer_ring);
  ctx->state = HYBRID_STATE_BOOT_BYPASS;
  /* Fail-closed boot: no evidence of standstill / Park / ignition state yet */
  ctx->last_esp_b.standstill = false;
  ctx->last_di_sys.gear = FSD_GEAR_INVALID;
  ctx->gear_fresh = false;
  ctx->lv_power_valid = false;
  ctx->ignition_off_confirmed = false;
  ctx->last_tx_angle_valid = false;
  fsd_tesla_nag_reset(&ctx->nag);

  if ((cfg != NULL) && fsd_config_validate(cfg)) {
    ctx->cfg = *cfg;
  } else {
    ctx->cfg = fsd_config_default_passthrough();
    ctx->fault_mask |= FSD_FAULT_INVALID_CONFIG;
  }
  fsd_hybrid_apply_proto_override(ctx);
}

static inline FsdHostGateContext fsd_hybrid_host_gate_ctx(const FsdHybridContext *ctx, uint32_t now_us) {
  const bool gear_fresh = ctx->gear_fresh && (fsd_elapsed_us(now_us, ctx->gear_last_ts_us) <= FSD_HOST_GEAR_FRESH_US);
  const bool lv_fresh = ctx->lv_power_valid &&
                        (fsd_elapsed_us(now_us, ctx->lv_power_last_ts_us) <= FSD_HOST_LV_FRESH_US);
  const FsdRxSlot *esp_slot = &ctx->safety.slots[FSD_RX_SLOT_ESP_B];
  const bool esp_b_fresh = fsd_safety_slot_valid(esp_slot) &&
                           (fsd_elapsed_us(now_us, esp_slot->last_ts_us) <= FSD_HOST_ESP_B_FRESH_US);
  /* OEM-idle evidence must be fresh: missing / stale 0x39B, 0x488 or 0x286 reads as active (fail closed) */
  const FsdRxSlot *das_status_slot = &ctx->safety.slots[FSD_RX_SLOT_DAS_STATUS];
  const FsdRxSlot *das_steer_slot = &ctx->safety.slots[FSD_RX_SLOT_DAS_STEERING];
  const FsdRxSlot *di_state_slot = &ctx->safety.slots[FSD_RX_SLOT_DI_STATE];
  const bool das_status_fresh = fsd_safety_slot_valid(das_status_slot) &&
                                (fsd_elapsed_us(now_us, das_status_slot->last_ts_us) <= das_status_slot->coop_fresh_us);
  const bool das_steer_fresh = fsd_safety_slot_valid(das_steer_slot) &&
                               (fsd_elapsed_us(now_us, das_steer_slot->last_ts_us) <= das_steer_slot->coop_fresh_us);
  const bool di_state_fresh = fsd_safety_slot_valid(di_state_slot) &&
                              (fsd_elapsed_us(now_us, di_state_slot->last_ts_us) <= di_state_slot->coop_fresh_us);
  const bool fsd_active = !das_status_fresh || !das_steer_fresh ||
                          fsd_is_ap_active_state(ctx->last_das_status.autopilot_state) ||
                          (ctx->last_steer_ctrl.logical_ctrl_type != FSD_STEER_CTRL_NONE);
  FsdHostGateContext g = {
    .coop_intervening = (ctx->state == HYBRID_STATE_COOP_ACTIVE) || (ctx->state == HYBRID_STATE_COOP_RETURNING),
    .lv_power_fresh = lv_fresh,
    .ignition_drive = ctx->ignition_drive,
    .esp_b_fresh = esp_b_fresh,
    .standstill = esp_b_fresh && ctx->last_esp_b.standstill && (fabsf(ctx->last_di_speed.speed_mps) <= 0.1f),
    .gear_fresh = gear_fresh,
    .gear = ctx->last_di_sys.gear,
    .fsd_active = fsd_active,
    .cruise_enabled = !di_state_fresh || ctx->last_di_state.cruise_enabled,
  };
  return g;
}

static inline FsdHostGateResult fsd_hybrid_check_host_cmd(FsdHybridContext *ctx, FsdHostCmd cmd, uint32_t now_us) {
  const FsdHostGateContext g = fsd_hybrid_host_gate_ctx(ctx, now_us);
  return fsd_host_check_cmd(cmd, &g, &ctx->host_stats);
}

/*
 * Safe runtime config update (only permitted when parked/unlocked via host gate).
 */
static inline FsdHostGateResult fsd_hybrid_update_config_from_host(FsdHybridContext *ctx,
                                                                   const FsdHybridConfig *new_cfg,
                                                                   uint32_t now_us) {
  const FsdHostGateResult gate = fsd_hybrid_check_host_cmd(ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, now_us);
  if (gate != FSD_HOST_OK) {
    return gate;
  }
  if (!fsd_config_validate(new_cfg)) {
    return FSD_HOST_ERR_UNKNOWN_CMD;
  }
  ctx->cfg = *new_cfg;
  ctx->fault_mask &= ~((uint32_t)FSD_FAULT_INVALID_CONFIG);
  fsd_tesla_nag_reset(&ctx->nag);
  fsd_hybrid_apply_proto_override(ctx);
  return FSD_HOST_OK;
}

/* RAM only. Keep the current intervention and TX reference intact during withdrawal. */
static inline FsdHostGateResult fsd_hybrid_set_runtime_modes(FsdHybridContext *ctx, int8_t coop_enabled,
                                                            int8_t nag_mode, uint32_t now_us) {
  if ((coop_enabled < -1) || (coop_enabled > 1) || (nag_mode < -1) || (nag_mode > 2)) {
    return FSD_HOST_ERR_UNKNOWN_CMD;
  }
  const FsdHostGateResult gate = fsd_hybrid_check_host_cmd(ctx, FSD_HOST_CMD_SET_RUNTIME_MODES, now_us);
  if (gate != FSD_HOST_OK) {
    return gate;
  }
  if (coop_enabled >= 0) {
    ctx->cfg.enabled = (uint8_t)coop_enabled;
    if ((coop_enabled == 0) && (ctx->state == HYBRID_STATE_COOP_ACTIVE)) {
      ctx->force_return_latch = true;
      ctx->state = HYBRID_STATE_COOP_RETURNING;
    }
  }
  if (nag_mode >= 0) {
    fsd_tesla_nag_on_mode_change(&ctx->nag, ctx->cfg.nag_mode, (uint8_t)nag_mode);
    ctx->cfg.nag_mode = (uint8_t)nag_mode;
  }
  fsd_config_seal(&ctx->cfg);
  return FSD_HOST_OK;
}

/* RAM only test option: 1 lets ARMING_WAIT open the relay while OEM AP/FSD is already active. */
static inline FsdHostGateResult fsd_hybrid_set_arm_policy(FsdHybridContext *ctx, uint8_t arm_while_ap,
                                                         uint32_t now_us) {
  if (arm_while_ap > 1U) {
    return FSD_HOST_ERR_UNKNOWN_CMD;
  }
  const FsdHostGateResult gate = fsd_hybrid_check_host_cmd(ctx, FSD_HOST_CMD_SET_RUNTIME_MODES, now_us);
  if (gate != FSD_HOST_OK) {
    return gate;
  }
  ctx->cfg.arm_while_ap_active = arm_while_ap;
  fsd_config_seal(&ctx->cfg);
  return FSD_HOST_OK;
}

static inline void fsd_hybrid_emit_telemetry(FsdHybridContext *ctx, uint32_t now_us) {
  const FsdHostGateContext g = fsd_hybrid_host_gate_ctx(ctx, now_us);
  uint16_t flags = 0U;
  if (fsd_hybrid_want_relay_intercept(ctx)) { flags |= FSD_TFLAG_RELAY_INTERCEPT; }
  if (ctx->ignition_drive)                  { flags |= FSD_TFLAG_IGNITION_DRIVE; }
  if (ctx->last_esp_status.brake_pressed)   { flags |= FSD_TFLAG_BRAKE_PRESSED; }
  if (ctx->last_di_speed.gas_pressed)       { flags |= FSD_TFLAG_GAS_PRESSED; }
  if (ctx->last_esp_b.standstill)           { flags |= FSD_TFLAG_STANDSTILL; }
  if (ctx->aeb_active)                      { flags |= FSD_TFLAG_AEB_ACTIVE; }
  if (fsd_hybrid_stock_parking(ctx))        { flags |= FSD_TFLAG_STOCK_PARKING; }
  if (ctx->cfg.enabled != 0U)               { flags |= FSD_TFLAG_COOP_ENABLED; }
  if (fsd_host_maintenance_unlocked(&g))    { flags |= FSD_TFLAG_MAINT_UNLOCKED; }
  if (ctx->last_0x488_modified)             { flags |= FSD_TFLAG_MODIFIED_0X488; }

  FsdTelemetryV1 pkt = {0};
  pkt.state = (uint8_t)ctx->state;
  pkt.ts_us = now_us;
  pkt.fault_mask = ctx->fault_mask;
  pkt.flags = flags;
  pkt.steer_proto = (uint8_t)ctx->steer_proto;
  pkt.steer_ctrl_type = ctx->last_steer_ctrl.logical_ctrl_type;
  pkt.fsd_angle_deg = ctx->last_steer_ctrl.angle_deg;
  pkt.out_angle_deg = ctx->last_out_angle_deg;
  pkt.override_angle_deg = ctx->coop.angle_override_deg;
  pkt.meas_angle_deg = ctx->last_epas.sas_deg;
  pkt.driver_torque_nm = ctx->last_epas.torque_nm;
  pkt.v_ego_mps = ctx->last_di_speed.speed_mps;
  pkt.v_esp_mps = ctx->last_esp_b.speed_mps;
  pkt.das_set_speed_kph = ctx->last_das_ctrl.set_speed_kph;
  pkt.das_accel_min_mps2 = ctx->last_das_ctrl.accel_min_mps2;
  pkt.das_accel_max_mps2 = ctx->last_das_ctrl.accel_max_mps2;
  pkt.das_autopilot_state = ctx->last_das_status.autopilot_state;
  pkt.das_alc_state = ctx->last_das_status.auto_lane_change_state;
  pkt.das_hands_on_state = ctx->last_das_status.hands_on_state;
  pkt.das_acc_state = ctx->last_das_ctrl.acc_state;
  pkt.das_aeb_event = ctx->last_das_ctrl.aeb_event;
  pkt.epas_hands_on_level = ctx->last_epas.hands_on_level;
  pkt.epas_eac_status = ctx->last_epas.eac_status;
  pkt.epas_eac_error = ctx->last_epas.eac_error_code;
  pkt.gear = ctx->last_di_sys.gear;
  pkt.blinkers = (uint8_t)((ctx->last_ui_warn.left_blinker ? 1U : 0U) |
                           (ctx->last_ui_warn.right_blinker ? 2U : 0U));
  pkt.blindspot = (uint8_t)((ctx->last_das_status.blindspot_left & 0x03U) |
                            ((ctx->last_das_status.blindspot_right & 0x03U) << 2U));
  pkt.fused_speed_limit_kph = ctx->last_das_status.fused_speed_limit_kph;
  pkt.voltage_mv = ctx->voltage_mv;
  pkt.accel_pedal_pos_pct = ctx->last_di_sys.accel_pedal_valid
                              ? (uint8_t)(ctx->last_di_sys.accel_pedal_pos_pct + 0.5f) : 255U;
  pkt.speed_units_kph = ctx->last_di_state.speed_units_kph ? 1U : 0U;
  pkt.rx_invalid_cnt = ctx->safety.rx_invalid_cnt;
  pkt.host_rejected_cnt = ctx->host_stats.rejected_cnt;
  (void)fsd_telem_ring_push(&ctx->telem_ring, &pkt);
}

static inline int16_t fsd_sat_i16(int32_t v) {
  return (int16_t)fsd_clampi(v, -32768, 32767);
}

static inline int32_t fsd_finite_01deg(float deg) {
  if (!isfinite(deg)) {
    return 0;
  }
  return fsd_deg_to_01deg(fsd_clampf(deg, -3000.0f, 3000.0f));
}

/* Record what EPAS actually receives (valid-checksum 0x488 forwarded or physically passed) */
static inline void fsd_hybrid_note_tx(FsdHybridContext *ctx, const FsdCanPacket *pkt) {
  if (!fsd_tesla_verify_checksum(pkt)) {
    return;
  }
  ctx->last_tx_angle_01deg = fsd_steering_phys_01deg(pkt);
  ctx->last_tx_angle_valid = true;
  ctx->last_tx_ts_us = pkt->ts_us;
  ctx->last_out_angle_deg = 0.1f * (float)ctx->last_tx_angle_01deg;
}

static inline void fsd_hybrid_emit_steer_event(FsdHybridContext *ctx, const FsdCanPacket *out_pkt,
                                               int32_t orig_01deg, int dest_bus, bool modified,
                                               uint8_t ctrl_type, FsdGuardReason reason) {
  FsdSteerEventV1 evt = {0};
  evt.state = (uint8_t)ctx->state;
  evt.ts_us = out_pkt->ts_us;
  evt.counter = (uint8_t)(out_pkt->data[2] & 0x0FU);
  evt.guard_reason = (uint8_t)reason;
  evt.dest_bus = (int8_t)dest_bus;
  evt.modified = modified ? 1U : 0U;
  evt.steer_proto = (uint8_t)ctx->steer_proto;
  evt.ctrl_type = ctrl_type;
  evt.steer_diag = (uint16_t)(0x8000U | ((uint32_t)ctx->last_epas.hands_on_level << 4U));
  if ((dest_bus >= 0) && (reason != FSD_GUARD_BAD_CHECKSUM)) {
    evt.steer_diag |= ctx->coop.limit_flags;
  }
  evt.orig_angle_01deg = fsd_sat_i16(orig_01deg);
  evt.out_angle_01deg = fsd_sat_i16(fsd_steering_phys_01deg(out_pkt));
  evt.override_01deg = fsd_sat_i16(fsd_finite_01deg(ctx->coop.angle_override_deg));
  evt.meas_angle_01deg = fsd_sat_i16(-ctx->last_epas.sas_can_01deg);
  evt.driver_torque_cnm = fsd_sat_i16(-ctx->last_epas.torque_can_cnm);
  const float v_cms = isfinite(ctx->last_di_speed.speed_mps) ? (ctx->last_di_speed.speed_mps * 100.0f) : 0.0f;
  evt.v_ego_cms = (uint16_t)fsd_clampf(v_cms + 0.5f, 0.0f, 65535.0f);
  (void)fsd_steer_ring_push(&ctx->steer_ring, &evt);
}

static inline float fsd_hybrid_v_min(const FsdHybridContext *ctx) {
  return (ctx->safety.v_ego_window.count > 0U) ? ctx->safety.v_ego_window.min_val
                                               : ctx->last_di_speed.speed_mps;
}

/* Leave cooperative authority: next frames pass OEM 0x488 unmodified */
static inline void fsd_hybrid_exit_coop(FsdHybridContext *ctx, float fsd_angle_deg) {
  ctx->state = HYBRID_STATE_PASSTHROUGH;
  if (!fsd_is_ap_active_state(ctx->last_das_status.autopilot_state)) {
    ctx->force_return_latch = false;
  }
  fsd_coop_reset(&ctx->coop, fsd_angle_deg);
}

static inline void fsd_hybrid_note_async_exit(FsdHybridContext *ctx, FsdGuardReason reason) {
  ctx->pending_exit_guard = reason;
#ifdef FSD_BLACK_PANDA
  ctx->force_return_latch = true;
  ctx->state = HYBRID_STATE_COOP_RETURNING;
#else
  fsd_hybrid_exit_coop(ctx, ctx->last_epas.sas_deg);
#endif
}

static inline bool fsd_hybrid_disengage_torque(const FsdHybridConfig *cfg, float torque_nm) {
#ifdef FSD_BLACK_PANDA
  return fabsf(torque_nm) > cfg->disengage_torque_nm;
#else
  return fabsf(torque_nm) >= cfg->disengage_torque_nm;
#endif
}

/*
 * Ordered guard evaluation for one 0x488 decision. Emergency/OEM-priority guards
 * come first; brake and hard driver override additionally arm the re-entry latch.
 */
static inline FsdGuardReason fsd_hybrid_guard_check(FsdHybridContext *ctx, const FsdSteeringControlMsg *sc,
                                                    uint32_t now_us) {
  const FsdEpasStatusMsg *ep = &ctx->last_epas;

  if (ctx->steer_proto == FSD_STEER_PROTO_UNKNOWN) {
    return FSD_GUARD_PROTO_UNKNOWN;
  }
  if (sc->logical_ctrl_type == FSD_STEER_CTRL_EMERGENCY_LANE_KEEP) {
    return FSD_GUARD_ELK;
  }
  if (ctx->last_das_ctrl.aeb_event != 0U) {
    return FSD_GUARD_AEB;
  }
  if (ctx->autopark_active) {
    return FSD_GUARD_AUTOPARK;
  }
  if (ctx->summon_active) {
    return FSD_GUARD_SUMMON;
  }
  if (ctx->last_esp_status.brake_pressed) {
    ctx->disengage_reentry_latch = true;
    return FSD_GUARD_BRAKE;
  }
  if ((ep->hands_on_level >= 3U) || fsd_hybrid_disengage_torque(&ctx->cfg, ep->torque_nm)) {
    ctx->disengage_reentry_latch = true;
    return FSD_GUARD_DRIVER_OVERRIDE;
  }
  if (!fsd_safety_coop_fresh(&ctx->safety, now_us)) {
    return FSD_GUARD_RX_STALE;
  }
  if (ctx->disengage_reentry_latch) {
    if ((fabsf(ep->torque_nm) <= ctx->cfg.deadzone_nm) && (ep->hands_on_level < 3U)) {
      ctx->disengage_reentry_latch = false;
    } else {
      return FSD_GUARD_REENTRY_LATCH;
    }
  }
  if ((ctx->cfg.enabled == 0U) && (ctx->state == HYBRID_STATE_PASSTHROUGH)) {
    return FSD_GUARD_CONFIG_DISABLED;
  }
  if (!fsd_is_ap_active_state(ctx->last_das_status.autopilot_state)) {
    return FSD_GUARD_AP_INACTIVE;
  }
  if ((ctx->last_di_sys.gear == FSD_GEAR_R) ||
      (ctx->last_di_speed.speed_mps < -FSD_COOP_STANDSTILL_VEGO_MPS) ||
      !fsd_is_steer_ctrl_coop_eligible(sc->logical_ctrl_type)) {
    return FSD_GUARD_CTRL_INELIGIBLE;
  }
  const bool epas_active = (ep->eac_status == FSD_EAC_ACTIVE) || (ep->eac_status == FSD_EAC_LKA);
  if (!epas_active || ep->steering_fault ||
      ((ep->eac_status == FSD_EAC_INHIBITED) && (ep->eac_error_code == 9U))) {
    return FSD_GUARD_EPAS_INACTIVE;
  }
#ifdef FSD_BLACK_PANDA
  if (!isfinite(sc->angle_deg) || (fabsf(sc->angle_deg) > FSD_BLACK_MAX_STEER_ANGLE_DEG)) {
    return FSD_GUARD_HIGH_G;
  }
#else
  if (fabsf(ctx->last_di_speed.speed_mps) <= FSD_COOP_STANDSTILL_VEGO_MPS) {
    return FSD_GUARD_STANDSTILL;
  }
  float max_angle_deg = 0.0f;
  float max_delta_deg = 0.0f;
  fsd_iso_angle_bounds_deg(fsd_hybrid_v_min(ctx), &max_angle_deg, &max_delta_deg);
  /* OEM already at/beyond ISO lateral limit: unconditionally pass OEM unmodified */
  if (!isfinite(max_angle_deg) || (fabsf(sc->angle_deg) >= max_angle_deg)) {
    return FSD_GUARD_HIGH_G;
  }
#endif
  return FSD_GUARD_NONE;
}

static inline void fsd_hybrid_update_speed(FsdHybridContext *ctx, bool is_esp, float speed_mps, uint32_t now_us) {
  const bool fresh = ctx->gear_fresh &&
                     (fsd_elapsed_us(now_us, ctx->gear_last_ts_us) <= ctx->safety.slots[FSD_RX_SLOT_DI_SPEED].coop_fresh_us);
  // The selector can reach D before the wheels stop rolling backwards.
  if (!fresh || (ctx->last_di_speed.speed_mps >= -FSD_COOP_STANDSTILL_VEGO_MPS) ||
      (fsd_elapsed_us(now_us, ctx->reverse_exit_us) > FSD_HOST_GEAR_FRESH_US)) {
    ctx->rolling_from_reverse = false;
  }
  const bool reverse = fresh && ((ctx->last_di_sys.gear == FSD_GEAR_R) || ctx->rolling_from_reverse);
  if (!fsd_safety_update_speeds(&ctx->safety, is_esp, speed_mps, reverse) && fsd_hybrid_want_relay_intercept(ctx)) {
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_SPEED_MISMATCH);
  }
}

/*
 * Observe every incoming CAN frame (Bus 0 and Bus 2) to update vehicle state,
 * protocol fingerprint, RX integrity, and fault detectors.
 */
static inline void fsd_hybrid_on_rx(FsdHybridContext *ctx, const FsdCanPacket *pkt) {
  if (pkt->extended != 0U) {
    return;
  }

  /* Auto-fingerprint HW4 / 2026+ 3-bit steering protocol */
  if (((pkt->bus == FSD_BUS_AP_PARTY) && (pkt->addr == FSD_CAN_ID_DAS_REDUNDANT_BRK)) ||
      ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_DI_AUTONOMY_HEALTH))) {
    ctx->seen_3bit_marker = true;
    fsd_hybrid_apply_proto_override(ctx);
  }

  /* Vehicle Drive ignition (0x221 on Bus 0, checksum + consecutive counter check) */
  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_LV_POWER_STATE) && (pkt->len == 8U)) {
    FsdLvPowerStateMsg lv = {0};
    if (fsd_tesla_verify_checksum(pkt) && fsd_decode_lv_power_state(pkt, &lv)) {
      if (ctx->lv_power_seen && (lv.counter == (uint8_t)((ctx->lv_power_counter_last + 1U) & 0x0FU))) {
        ctx->ignition_drive = lv.drive_active;
        ctx->ignition_last_ts_us = pkt->ts_us;
        ctx->lv_power_valid = true;
        ctx->lv_power_last_ts_us = pkt->ts_us;
        ctx->ignition_off_confirmed = !lv.drive_active;
      }
      ctx->lv_power_counter_last = lv.counter;
      ctx->lv_power_seen = true;
    }
    return;
  }

  /* Optional Bus 0 gear (0x118) for Park maintenance unlock */
  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_DI_SYSTEM_STATUS) && (pkt->len == 8U)) {
    if (fsd_tesla_verify_checksum(pkt)) {
      const uint8_t previous = ctx->last_di_sys.gear;
      (void)fsd_decode_di_system_status(pkt, &ctx->last_di_sys);
      if (previous != ctx->last_di_sys.gear) {
        ctx->rolling_from_reverse = (previous == FSD_GEAR_R) && (ctx->last_di_sys.gear == FSD_GEAR_D) &&
                                    ctx->gear_fresh && (fsd_elapsed_us(pkt->ts_us, ctx->gear_last_ts_us) <=
                                    ctx->safety.slots[FSD_RX_SLOT_DI_SPEED].coop_fresh_us) &&
                                    (ctx->last_di_speed.speed_mps < -FSD_COOP_STANDSTILL_VEGO_MPS);
        ctx->reverse_exit_us = pkt->ts_us;
      }
      ctx->gear_fresh = true;
      ctx->gear_last_ts_us = pkt->ts_us;
    }
    return;
  }

  /* Optional Bus 0 UI warning (0x311) */
  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_UI_WARNING) && (pkt->len == 7U)) {
    if (fsd_tesla_verify_checksum(pkt)) {
      (void)fsd_decode_ui_warning(pkt, &ctx->last_ui_warn);
    }
    return;
  }

  /* Critical safety-checked RX messages */
  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_EPAS_SYS_STATUS) && (pkt->len == 8U)) {
    FsdEpasStatusMsg epas = {0};
    (void)fsd_decode_epas_status(pkt, &epas);
    ctx->last_epas_rx_valid = false;
    if (fsd_safety_rx_check(&ctx->safety, pkt, epas.sas_qf_valid)) {
      ctx->last_epas_rx_valid = true;
      ctx->last_epas = epas;
      if ((epas.eac_status == FSD_EAC_FAULT) || epas.steering_fault) {
        ctx->vehicle_fault_seen = true;
        if (fsd_hybrid_want_relay_intercept(ctx)) {
          fsd_hybrid_enter_fault(ctx, FSD_FAULT_EPAS_FAULT);
        }
      } else {
        /* Latch transient hard pull / hands-on>=3 immediately on 100 Hz 0x370 so a brief peak cannot be missed */
        const bool hard_override = (epas.hands_on_level >= 3U) ||
                                   fsd_hybrid_disengage_torque(&ctx->cfg, epas.torque_nm) ||
                                   ((epas.eac_status == FSD_EAC_INHIBITED) && (epas.eac_error_code == 9U));
        if (hard_override) {
          ctx->disengage_reentry_latch = true;
          if ((ctx->state == HYBRID_STATE_COOP_ACTIVE) || (ctx->state == HYBRID_STATE_COOP_RETURNING)) {
            fsd_hybrid_note_async_exit(ctx, FSD_GUARD_DRIVER_OVERRIDE);
          }
        }
      }
    } else if (fsd_hybrid_want_relay_intercept(ctx) &&
               (ctx->safety.slots[FSD_RX_SLOT_EPAS_STATUS].wrong_counters >= FSD_MAX_WRONG_COUNTERS)) {
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
    }
    return;
  }

  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_DI_SPEED) && (pkt->len == 8U)) {
    FsdDiSpeedMsg spd = {0};
    (void)fsd_decode_di_speed(pkt, &spd);
    if (fsd_safety_rx_check(&ctx->safety, pkt, true)) {
      ctx->last_di_speed = spd;
      const uint16_t nag_speed_raw = (uint16_t)(((uint16_t)pkt->data[2] << 4U) | ((uint16_t)pkt->data[1] >> 4U));
      fsd_tesla_nag_on_speed(&ctx->nag, nag_speed_raw, pkt->ts_us);
      fsd_hybrid_update_speed(ctx, false, spd.speed_mps, pkt->ts_us);
    } else if (fsd_hybrid_want_relay_intercept(ctx) &&
               (ctx->safety.slots[FSD_RX_SLOT_DI_SPEED].wrong_counters >= FSD_MAX_WRONG_COUNTERS)) {
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
    }
    return;
  }

  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_ESP_B) && (pkt->len == 8U)) {
    FsdEspBMsg esp = {0};
    (void)fsd_decode_esp_b(pkt, &esp);
    if (fsd_safety_rx_check(&ctx->safety, pkt, esp.wheel_speeds_qf)) {
      ctx->last_esp_b = esp;
      fsd_hybrid_update_speed(ctx, true, esp.speed_mps, pkt->ts_us);
    } else if (fsd_hybrid_want_relay_intercept(ctx) &&
               (ctx->safety.slots[FSD_RX_SLOT_ESP_B].wrong_counters >= FSD_MAX_WRONG_COUNTERS)) {
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
    }
    return;
  }

  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_ESP_STATUS) && (pkt->len == 8U)) {
    FsdEspStatusMsg brk = {0};
    (void)fsd_decode_esp_status(pkt, &brk);
    if (fsd_safety_rx_check(&ctx->safety, pkt, brk.qf_valid)) {
      ctx->last_esp_status = brk;
      if (brk.brake_pressed) {
        ctx->disengage_reentry_latch = true;
      }
      if (brk.brake_pressed && ((ctx->state == HYBRID_STATE_COOP_ACTIVE) || (ctx->state == HYBRID_STATE_COOP_RETURNING))) {
        fsd_hybrid_note_async_exit(ctx, FSD_GUARD_BRAKE);
      }
    } else if (fsd_hybrid_want_relay_intercept(ctx) &&
               (ctx->safety.slots[FSD_RX_SLOT_ESP_STATUS].wrong_counters >= FSD_MAX_WRONG_COUNTERS)) {
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
    }
    return;
  }

  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_DI_STATE) && (pkt->len == 8U)) {
    FsdDiStateMsg di = {0};
    (void)fsd_decode_di_state(pkt, &di);
    if (fsd_safety_rx_check(&ctx->safety, pkt, true)) {
      if (di.summon_now && !ctx->summon_prev && !ctx->cruise_enabled_prev) {
        ctx->summon_active = true;
      }
      if (!di.summon_now) {
        ctx->summon_active = false;
      }
      ctx->summon_prev = di.summon_now;
      ctx->cruise_enabled_prev = di.cruise_enabled && !fsd_hybrid_stock_parking(ctx);
      ctx->last_di_state = di;
    } else if (fsd_hybrid_want_relay_intercept(ctx) &&
               (ctx->safety.slots[FSD_RX_SLOT_DI_STATE].wrong_counters >= FSD_MAX_WRONG_COUNTERS)) {
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
    }
    return;
  }

  if ((pkt->bus == FSD_BUS_AP_PARTY) && (pkt->addr == FSD_CAN_ID_DAS_CONTROL) && (pkt->len == 8U)) {
    FsdDasControlMsg dc = {0};
    (void)fsd_decode_das_control(pkt, &dc);
    if (fsd_safety_rx_check(&ctx->safety, pkt, true)) {
      ctx->last_das_ctrl = dc;
      ctx->aeb_active = (dc.aeb_event != 0U); /* 1=active, 2=fault, 3=SNA all inhibit coop */
      ctx->autopark_active = fsd_is_autopark_acc_state(dc.acc_state);
      if ((ctx->aeb_active || ctx->autopark_active) &&
          ((ctx->state == HYBRID_STATE_COOP_ACTIVE) || (ctx->state == HYBRID_STATE_COOP_RETURNING))) {
        fsd_hybrid_note_async_exit(ctx, ctx->aeb_active ? FSD_GUARD_AEB : FSD_GUARD_AUTOPARK);
      }
    } else if (fsd_hybrid_want_relay_intercept(ctx) &&
               (ctx->safety.slots[FSD_RX_SLOT_DAS_CONTROL].wrong_counters >= FSD_MAX_WRONG_COUNTERS)) {
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
    }
    return;
  }

  if ((pkt->bus == FSD_BUS_AP_PARTY) && (pkt->addr == FSD_CAN_ID_DAS_STATUS) && (pkt->len == 8U)) {
    FsdDasStatusMsg ds = {0};
    (void)fsd_decode_das_status(pkt, &ds);
    if (fsd_safety_rx_check(&ctx->safety, pkt, true)) {
      ctx->last_das_status = ds;
      fsd_tesla_nag_on_das(&ctx->nag, ds.autopilot_state, ds.hands_on_state, pkt->ts_us);
      if (fsd_is_ap_fault_state(ds.autopilot_state)) {
        ctx->vehicle_fault_seen = true;
        if (fsd_hybrid_want_relay_intercept(ctx)) {
          fsd_hybrid_enter_fault(ctx, FSD_FAULT_OEM_AP_FAULT);
        }
      }
    } else if (fsd_hybrid_want_relay_intercept(ctx) &&
               (ctx->safety.slots[FSD_RX_SLOT_DAS_STATUS].wrong_counters >= FSD_MAX_WRONG_COUNTERS)) {
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
    }
    return;
  }

  if ((pkt->bus == FSD_BUS_AP_PARTY) && (pkt->addr == FSD_CAN_ID_DAS_STEERING_CTRL) && (pkt->len == 4U)) {
    FsdSteeringControlMsg sc = {0};
    (void)fsd_decode_steering_control(pkt, ctx->steer_proto, &sc);
    if (fsd_safety_rx_check(&ctx->safety, pkt, true)) {
      ctx->last_steer_ctrl = sc;
    } else if (fsd_hybrid_want_relay_intercept(ctx) &&
               (ctx->safety.slots[FSD_RX_SLOT_DAS_STEERING].wrong_counters >= FSD_MAX_WRONG_COUNTERS)) {
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
    }
  }
}

static inline int32_t fsd_hybrid_clamp_tx_angle_01deg(int32_t desired, int32_t last_tx,
                                                      int32_t max_angle, int32_t max_delta) {
  const int32_t rate_limited = fsd_clampi(desired, last_tx - max_delta, last_tx + max_delta);
  return fsd_clampi(rate_limited, -max_angle, max_angle);
}

#ifdef FSD_BLACK_PANDA
static inline FsdGuardReason fsd_black_handoff_0x488(FsdHybridContext *ctx, FsdCanPacket *pkt,
                                                      const FsdSteeringControlMsg *sc, FsdGuardReason reason) {
  const FsdEpasStatusMsg *ep = &ctx->last_epas;
  const bool epas_active = (ep->eac_status == FSD_EAC_ACTIVE) || (ep->eac_status == FSD_EAC_LKA);
  if ((ctx->state == HYBRID_STATE_PASSTHROUGH) || (sc->logical_ctrl_type == FSD_STEER_CTRL_NONE) ||
      !epas_active || ep->steering_fault || !ctx->last_tx_angle_valid ||
      (reason == FSD_GUARD_PROTO_UNKNOWN) || (reason == FSD_GUARD_AUTOPARK) || (reason == FSD_GUARD_SUMMON) ||
      (reason == FSD_GUARD_AP_INACTIVE) || (reason == FSD_GUARD_EPAS_INACTIVE) || (reason == FSD_GUARD_HIGH_G)) {
    fsd_hybrid_exit_coop(ctx, sc->angle_deg);
    return reason;
  }

  ctx->state = HYBRID_STATE_COOP_RETURNING;
  ctx->force_return_latch = true;
  if ((reason == FSD_GUARD_BRAKE) || (reason == FSD_GUARD_DRIVER_OVERRIDE) || (reason == FSD_GUARD_RX_STALE)) {
    ctx->disengage_reentry_latch = true;
  }

  const uint32_t dt_us = fsd_elapsed_us(pkt->ts_us, ctx->last_tx_ts_us);
  int32_t lim_angle_01deg = 0;
  int32_t lim_delta_01deg = 0;
  if (!fsd_black_epas_bounds_01deg(dt_us, &lim_angle_01deg, &lim_delta_01deg)) {
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_LIMITER_VIOLATION);
    return FSD_GUARD_LIMITER_FAULT;
  }
  const int32_t orig_01deg = fsd_steering_phys_01deg(pkt);
  const int32_t last_tx = ctx->last_tx_angle_01deg;
  const int32_t out_01deg = fsd_hybrid_clamp_tx_angle_01deg(orig_01deg, last_tx,
                                                           lim_angle_01deg - 1, lim_delta_01deg - 1);
  if (!fsd_black_epas_verify_angle_01deg(out_01deg, last_tx, dt_us)) {
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_LIMITER_VIOLATION);
    return FSD_GUARD_LIMITER_FAULT;
  }
  /* Exact equality means the OEM frame itself passed verification. */
  if (out_01deg == orig_01deg) {
    fsd_hybrid_exit_coop(ctx, sc->angle_deg);
    return reason;
  }
  if (!fsd_encode_steering_01deg_inplace(pkt, out_01deg)) {
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_LIMITER_VIOLATION);
    return FSD_GUARD_LIMITER_FAULT;
  }
  ctx->coop.out_angle_last_deg = 0.1f * (float)out_01deg;
  ctx->coop.fsd_angle_last_deg = sc->angle_deg;
  ctx->coop.angle_override_deg = 0.1f * (float)(out_01deg - orig_01deg);
  ctx->coop.limit_flags = 4U;
  ctx->last_0x488_modified = true;
  /* A transient guard still requires a complete handoff. */
  ctx->pending_exit_guard = reason;
  return reason;
}
#endif

/*
 * Cooperative decision for one valid-length Bus 2 0x488 frame while the relay intercepts.
 * May modify pkt in place. Returns the guard reason; FSD_GUARD_LIMITER_FAULT means drop.
 */
static inline FsdGuardReason fsd_hybrid_decide_0x488(FsdHybridContext *ctx, FsdCanPacket *pkt,
                                                     const FsdSteeringControlMsg *sc) {
  ctx->last_0x488_modified = false;

  /* Never touch a corrupt incoming 0x488 frame */
  if (!fsd_tesla_verify_checksum(pkt)) {
    return FSD_GUARD_BAD_CHECKSUM;
  }

  /* Hold strictly unmodified forwarding during the post-split relay settle window */
  if (!ctx->intercept_settled) {
    fsd_hybrid_exit_coop(ctx, sc->angle_deg);
    return FSD_GUARD_NO_TX_REF;
  }

  const FsdGuardReason async_exit = ctx->pending_exit_guard;
  ctx->pending_exit_guard = FSD_GUARD_NONE;

  const FsdGuardReason guard = fsd_hybrid_guard_check(ctx, sc, pkt->ts_us);
#ifdef FSD_BLACK_PANDA
  if ((guard != FSD_GUARD_NONE) || (async_exit != FSD_GUARD_NONE)) {
    return fsd_black_handoff_0x488(ctx, pkt, sc, (guard != FSD_GUARD_NONE) ? guard : async_exit);
  }
#else
  if (guard != FSD_GUARD_NONE) {
    if ((guard == FSD_GUARD_RX_STALE) &&
        ((ctx->state == HYBRID_STATE_COOP_ACTIVE) || (ctx->state == HYBRID_STATE_COOP_RETURNING))) {
      /* Require driver release into deadzone before re-entering after an RX-corruption exit */
      ctx->disengage_reentry_latch = true;
    }
    fsd_hybrid_exit_coop(ctx, sc->angle_deg);
    return guard;
  }
  if (async_exit != FSD_GUARD_NONE) {
    fsd_hybrid_exit_coop(ctx, sc->angle_deg);
    return async_exit;
  }
#endif

  float threshold = ctx->cfg.deadzone_nm;
#ifdef FSD_BLACK_PANDA
  // Hysteresis on release only. Keep the entry threshold and hard override unchanged.
  if (ctx->state == HYBRID_STATE_COOP_ACTIVE) { threshold -= 0.1f; }
#endif
  const bool above_deadzone = fabsf(ctx->last_epas.torque_nm) > threshold;
  /* Clear forced-return latch only after driver releases inside deadzone */
  if (!above_deadzone) {
    ctx->force_return_latch = false;
  }

  const float v_min = fsd_hybrid_v_min(ctx);
#ifdef FSD_BLACK_PANDA
  const bool near_limit = false;
  const bool expired = false;
#else
  float max_angle_deg = 0.0f;
  float max_delta_deg = 0.0f;
  fsd_iso_angle_bounds_deg(v_min, &max_angle_deg, &max_delta_deg);
  /* High-G curve: start a smooth bounded withdrawal before reaching the ISO limit */
  const bool near_limit =
    (fabsf(sc->angle_deg) >= (FSD_HIGH_G_WITHDRAW_OEM_FRAC * max_angle_deg)) ||
    (fabsf(sc->angle_deg + ctx->coop.angle_override_deg) >= (FSD_HIGH_G_WITHDRAW_OUT_FRAC * max_angle_deg));

  const bool expired = fsd_elapsed_us(pkt->ts_us, ctx->coop.intervention_start_us) >= ctx->cfg.max_intervention_ms * 1000U;
#endif
  FsdGuardReason reason = FSD_GUARD_NONE;
  if (ctx->state == HYBRID_STATE_PASSTHROUGH) {
    if (!above_deadzone) {
      fsd_coop_reset(&ctx->coop, sc->angle_deg);
      return FSD_GUARD_NONE;
    }
    if (ctx->force_return_latch || near_limit || !ctx->last_tx_angle_valid) {
      fsd_coop_reset(&ctx->coop, sc->angle_deg);
      return ctx->force_return_latch ? FSD_GUARD_FORCE_RETURN
           : near_limit              ? FSD_GUARD_HIGH_G
                                     : FSD_GUARD_NO_TX_REF;
    }
    ctx->state = HYBRID_STATE_COOP_ACTIVE;
    fsd_coop_reset_with_tx_ref(&ctx->coop, sc->angle_deg, 0.1f * (float)ctx->last_tx_angle_01deg);
#ifdef FSD_BLACK_PANDA
    ctx->coop.fsd_angle_last_deg = ctx->last_out_angle_deg;
#endif
    ctx->coop.intervention_active = true;
    ctx->coop.intervention_start_us = pkt->ts_us;
  } else if (ctx->state == HYBRID_STATE_COOP_ACTIVE) {
    if (near_limit) {
      ctx->force_return_latch = true;
      ctx->state = HYBRID_STATE_COOP_RETURNING;
      reason = FSD_GUARD_HIGH_G_WITHDRAW;
    } else if (!above_deadzone) {
      ctx->state = HYBRID_STATE_COOP_RETURNING;
    } else if (expired) {
      ctx->force_return_latch = true;
      ctx->state = HYBRID_STATE_COOP_RETURNING;
      reason = FSD_GUARD_FORCE_RETURN;
    }
  } else if (ctx->state == HYBRID_STATE_COOP_RETURNING) {
    if (near_limit) {
      ctx->force_return_latch = true;
      reason = FSD_GUARD_HIGH_G_WITHDRAW;
    } else if (above_deadzone && expired) {
      ctx->force_return_latch = true;
      reason = FSD_GUARD_FORCE_RETURN;
    } else if (above_deadzone && !ctx->force_return_latch && (ctx->cfg.enabled != 0U)) {
      /* Reapplying torque before zero offset is still the same intervention. */
      ctx->state = HYBRID_STATE_COOP_ACTIVE;
    } else if (ctx->force_return_latch) {
      reason = FSD_GUARD_FORCE_RETURN;
    }
  }

  if (!ctx->last_tx_angle_valid) {
    fsd_hybrid_exit_coop(ctx, sc->angle_deg);
    return FSD_GUARD_NO_TX_REF;
  }

  const uint32_t dt_us = fsd_elapsed_us(pkt->ts_us, ctx->last_tx_ts_us);
  int32_t lim_angle_01deg = 0;
  int32_t lim_delta_01deg = 0;
#ifdef FSD_BLACK_PANDA
  if (!fsd_black_epas_bounds_01deg(dt_us, &lim_angle_01deg, &lim_delta_01deg)) {
#else
  if (!fsd_iso_bounds_01deg(v_min, dt_us, &lim_angle_01deg, &lim_delta_01deg)) {
#endif
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_LIMITER_VIOLATION);
    return FSD_GUARD_LIMITER_FAULT;
  }
  const bool returning_only = (ctx->state == HYBRID_STATE_COOP_RETURNING);
  const float out_deg = fsd_coop_step(&ctx->coop, &ctx->cfg, sc->angle_deg, ctx->last_epas.torque_nm,
                                      ctx->last_di_speed.speed_mps, v_min, returning_only);
  /* Final integer limiter on what EPAS will receive, relative to the last transmitted frame */
  if (!isfinite(out_deg) || (fabsf(out_deg) > 1000.0f)) {
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_LIMITER_VIOLATION);
    return FSD_GUARD_LIMITER_FAULT;
  }
  const int32_t last_tx = ctx->last_tx_angle_01deg;
  const int32_t out_01deg = fsd_hybrid_clamp_tx_angle_01deg(fsd_deg_to_01deg(out_deg), last_tx,
                                                           lim_angle_01deg - 1, lim_delta_01deg - 1);

  if (out_01deg != fsd_deg_to_01deg(out_deg)) {
    ctx->coop.limit_flags |= 4U;
    ctx->coop.out_angle_last_deg = 0.1f * (float)out_01deg;
    /* Include the final integer limiter in dev-sp's saturation feedback. */
    ctx->coop.angle_override_deg = fsd_coop_unwind_saturation(ctx->coop.angle_override_deg,
                                                              out_deg - 0.1f * (float)out_01deg);
  }

  /* Independently verify the exact integer before modifying the CAN payload. */
#ifdef FSD_BLACK_PANDA
  if (!fsd_black_epas_verify_angle_01deg(out_01deg, last_tx, dt_us)) {
#else
  if (!fsd_iso_verify_angle_01deg(out_01deg, last_tx, dt_us, v_min)) {
#endif
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_LIMITER_VIOLATION);
    return FSD_GUARD_LIMITER_FAULT;
  }

  const int32_t orig_01deg = fsd_steering_phys_01deg(pkt);
  if (returning_only && (ctx->coop.angle_override_deg == 0.0f) &&
#ifdef FSD_BLACK_PANDA
      (out_01deg == orig_01deg) &&
      fsd_black_epas_verify_angle_01deg(orig_01deg, last_tx, dt_us)) {
#else
      (fsd_clampi(out_01deg - orig_01deg, -1, 1) == (out_01deg - orig_01deg)) &&
      fsd_iso_verify_angle_01deg(orig_01deg, last_tx, dt_us, v_min)) {
#endif
    /* Return complete: OEM frame satisfies the exact bounds, leave it unmodified. */
    ctx->state = HYBRID_STATE_PASSTHROUGH;
    fsd_coop_reset(&ctx->coop, sc->angle_deg);
    return reason;
  }

  if (!fsd_encode_steering_01deg_inplace(pkt, out_01deg)) {
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_LIMITER_VIOLATION);
    return FSD_GUARD_LIMITER_FAULT;
  }
  // Black retains fractional steps unless the integer limiter intervened.
#ifndef FSD_BLACK_PANDA
  ctx->coop.out_angle_last_deg = 0.1f * (float)out_01deg;
#endif
  ctx->last_0x488_modified = (out_01deg != orig_01deg);
  return reason;
}

/*
 * Inline Modify-on-Forward hook called by Panda CAN RX ISR BEFORE forwarding.
 * Returns destination bus (0 or 2), or FSD_BUS_DROP (-1) when relay is closed
 * (physical direct pass-through) or packet is not forwarded.
 */
static inline int fsd_hybrid_fwd_transform(FsdHybridContext *ctx, FsdCanPacket *pkt) {
  const bool is_0x488 = (pkt->extended == 0U) && (pkt->bus == FSD_BUS_AP_PARTY) &&
                        (pkt->addr == FSD_CAN_ID_DAS_STEERING_CTRL) && (pkt->len == 4U);

  if (!fsd_hybrid_want_relay_intercept(ctx)) {
    /* Relay closed: EPAS receives the OEM frame directly; keep the tx reference current */
    if (is_0x488) {
      fsd_hybrid_note_tx(ctx, pkt);
    }
    return FSD_BUS_DROP;
  }

  if (!ctx->intercept_settled &&
      ((int32_t)(pkt->ts_us - ctx->intercept_start_us) >= (int32_t)FSD_RELAY_SETTLE_US)) {
    ctx->intercept_settled = true;
  }

  const int dest_bus = (pkt->bus == FSD_BUS_AP_PARTY) ? (int)FSD_BUS_PARTY
                     : (pkt->bus == FSD_BUS_PARTY)    ? (int)FSD_BUS_AP_PARTY
                                                      : FSD_BUS_DROP;

  /*
   * Tesla hands-on nag: rewrite only the forwarded Bus 0 -> Bus 2 copy of 0x370, after on_rx() has
   * already fed the untouched real 0x370 into safety/coop. The real Bus 0 frame EPAS receives is
   * never changed here, and Bus 1 is never touched.
   */
  if ((dest_bus == (int)FSD_BUS_AP_PARTY) && (pkt->extended == 0U) && (pkt->bus == FSD_BUS_PARTY) &&
      (pkt->addr == FSD_CAN_ID_EPAS_SYS_STATUS) && (pkt->len == 8U)) {
    if (ctx->intercept_settled && ctx->last_tx_angle_valid && ctx->last_epas_rx_valid) {
      (void)fsd_tesla_nag_transform_0x370(&ctx->nag, ctx->cfg.nag_mode, pkt);
    } else {
      ctx->nag.kill_prev_hands_on_req = 0U;
      fsd_tesla_nag_sl_clear(&ctx->nag);
    }
    return dest_bus;
  }

  /* Only standard Bus 2 -> Bus 0 0x488 is ever eligible; extended frames route untouched */
  if ((dest_bus < 0) || !is_0x488) {
    return dest_bus;
  }

  const int32_t orig_01deg = fsd_steering_phys_01deg(pkt);
  FsdSteeringControlMsg sc = {0};
  (void)fsd_decode_steering_control(pkt, ctx->steer_proto, &sc);

  const FsdGuardReason reason = fsd_hybrid_decide_0x488(ctx, pkt, &sc);
  const int out_dest = (reason == FSD_GUARD_LIMITER_FAULT) ? FSD_BUS_DROP : dest_bus;
  if ((out_dest >= 0) && ctx->intercept_settled) {
    fsd_hybrid_note_tx(ctx, pkt);
  }
  fsd_hybrid_emit_steer_event(ctx, pkt, orig_01deg, out_dest, ctx->last_0x488_modified,
                              sc.logical_ctrl_type, reason);
  return out_dest;
}

/*
 * Recommended single-entry CAN RX ISR wrapper: always observes the untouched
 * incoming OEM frame first, then transforms/routes if relay intercept is active.
 */
static inline int fsd_hybrid_process_rx_and_fwd(FsdHybridContext *ctx, FsdCanPacket *pkt) {
  fsd_hybrid_on_rx(ctx, pkt);
  return fsd_hybrid_fwd_transform(ctx, pkt);
}

/*
 * Periodic 10 Hz supervisor tick (completely independent of C3 845 heartbeat).
 */
static inline void fsd_hybrid_tick_10hz(FsdHybridContext *ctx, uint32_t now_us,
                                        bool harness_ready, uint16_t voltage_mv) {
  ctx->harness_ready = harness_ready;
  ctx->voltage_mv = voltage_mv;

  /* Actively expire stale maintenance/ignition evidence so 71.6 min uint32 wrap cannot revive it */
  if (ctx->lv_power_valid && (fsd_elapsed_us(now_us, ctx->lv_power_last_ts_us) > FSD_HOST_LV_FRESH_US)) {
    ctx->lv_power_valid = false;
    ctx->ignition_off_confirmed = false;
    ctx->lv_power_seen = false;
  }
  if (ctx->gear_fresh && (fsd_elapsed_us(now_us, ctx->gear_last_ts_us) > FSD_HOST_GEAR_FRESH_US)) {
    ctx->gear_fresh = false;
  }

  /* Expire Drive ignition if 0x221 goes silent for > 2 s */
  if (ctx->ignition_drive && (fsd_elapsed_us(now_us, ctx->ignition_last_ts_us) > 2000000U)) {
    ctx->ignition_drive = false;
  }

  const bool rx_fresh_ok = fsd_safety_check_timeouts(&ctx->safety, now_us);
  const bool had_rx_break = fsd_safety_take_continuity_break(&ctx->safety);
  const bool had_vehicle_fault = ctx->vehicle_fault_seen;
  ctx->vehicle_fault_seen = false;
  const bool vehicle_ok = !had_vehicle_fault &&
                          (ctx->last_epas.eac_status != FSD_EAC_FAULT) && !ctx->last_epas.steering_fault &&
                          !fsd_is_ap_fault_state(ctx->last_das_status.autopilot_state);
  if (ctx->safety.slots[FSD_RX_SLOT_DAS_STEERING].lagging) {
    ctx->last_tx_angle_valid = false;
  }
  const bool all_healthy = rx_fresh_ok && fsd_safety_all_healthy(&ctx->safety);

  switch (ctx->state) {
    case HYBRID_STATE_BOOT_BYPASS:
      ctx->healthy_window_active = false;
      ctx->intercept_settled = false;
      ctx->intercept_stable_reset = false;
      if (ctx->ignition_off_confirmed && !ctx->ignition_drive) {
        ctx->auto_recovery_cnt = 0U;
      }
      if (harness_ready && ctx->ignition_drive && ((ctx->fault_mask & FSD_FAULT_INVALID_CONFIG) == 0U)) {
        ctx->state = HYBRID_STATE_ARMING_WAIT;
      }
      break;

    case HYBRID_STATE_ARMING_WAIT: {
      if (!harness_ready || !ctx->ignition_drive) {
        ctx->healthy_window_active = false;
        if (ctx->ignition_off_confirmed && !ctx->ignition_drive) {
          ctx->auto_recovery_cnt = 0U;
        }
        ctx->state = HYBRID_STATE_BOOT_BYPASS;
        break;
      }
      /* Require continuous fresh healthy samples and no vehicle faults throughout arming */
      if (!all_healthy || !vehicle_ok || !fsd_safety_coop_fresh(&ctx->safety, now_us) ||
          !fsd_safety_arming_samples_ok(&ctx->safety)) {
        ctx->healthy_window_active = false;
        break;
      }
      if (had_rx_break) {
        /* Any freshness gap, invalid sample, or counter glitch between ticks restarts the arming window */
        ctx->healthy_window_active = true;
        ctx->healthy_since_us = now_us;
        break;
      }
      if (!ctx->healthy_window_active) {
        ctx->healthy_window_active = true;
        ctx->healthy_since_us = now_us;
      }
      /* Defer relay open while OEM TACC/FSD/steering is already active */
      const bool oem_idle = !ctx->last_di_state.cruise_enabled &&
                            !fsd_is_ap_active_state(ctx->last_das_status.autopilot_state) &&
                            (ctx->last_steer_ctrl.logical_ctrl_type == FSD_STEER_CTRL_NONE);
      if ((oem_idle || (ctx->cfg.arm_while_ap_active != 0U)) &&
          (fsd_elapsed_us(now_us, ctx->healthy_since_us) >= (ctx->cfg.arming_healthy_ms * 1000U))) {
        ctx->state = HYBRID_STATE_PASSTHROUGH;
        ctx->intercept_settled = false;
        ctx->intercept_stable_reset = false;
        ctx->intercept_start_us = now_us;
        ctx->last_tx_angle_valid = false; /* Require a fresh post-settle TX reference before modifying */
        fsd_coop_reset(&ctx->coop, ctx->last_epas.sas_deg);
      }
      break;
    }

    case HYBRID_STATE_PASSTHROUGH:
    case HYBRID_STATE_COOP_ACTIVE:
    case HYBRID_STATE_COOP_RETURNING:
      if (!harness_ready || !ctx->ignition_drive) {
        /* Clean vehicle power-off: release relay to physical direct pass-through */
        ctx->state = HYBRID_STATE_BOOT_BYPASS;
        ctx->healthy_window_active = false;
        ctx->intercept_settled = false;
        ctx->intercept_stable_reset = false;
        if (ctx->ignition_off_confirmed && !ctx->ignition_drive) {
          ctx->auto_recovery_cnt = 0U;
        }
        ctx->pending_exit_guard = FSD_GUARD_NONE;
        fsd_tesla_nag_reset(&ctx->nag);
        fsd_coop_reset(&ctx->coop, 0.0f);
        break;
      }
      if (!ctx->intercept_settled &&
          ((int32_t)(now_us - ctx->intercept_start_us) >= (int32_t)FSD_RELAY_SETTLE_US)) {
        ctx->intercept_settled = true;
      }
      /*
       * A single bad checksum/QF frame only rejects that sample and exits coop via RX_STALE.
       * Timeouts, speed mismatch or sustained errors fault.
       */
      if (!rx_fresh_ok) {
        fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_TIMEOUT);
      } else if (ctx->safety.speed_mismatch) {
        fsd_hybrid_enter_fault(ctx, FSD_FAULT_SPEED_MISMATCH);
      } else if (fsd_safety_has_hard_rx_fault(&ctx->safety)) {
        fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
      } else if (!ctx->intercept_stable_reset &&
                 (fsd_elapsed_us(now_us, ctx->intercept_start_us) >= (FSD_FAULT_RECOVERY_RESET_MS * 1000U))) {
        ctx->intercept_stable_reset = true;
        ctx->auto_recovery_cnt = 0U;
      }
      break;

    case HYBRID_STATE_FAULT_BYPASS: {
      /*
       * Clear latched fault only on a positively validated (checksum + consecutive counter)
       * 0x221 reporting drive inactive; a missing/timed-out 0x221 never clears it.
       */
      if (ctx->ignition_off_confirmed && !ctx->ignition_drive &&
          ((ctx->fault_mask & FSD_FAULT_INVALID_CONFIG) == 0U)) {
        ctx->fault_mask = FSD_FAULT_NONE;
        fsd_safety_init(&ctx->safety);
        ctx->healthy_window_active = false;
        ctx->vehicle_fault_seen = false;
        ctx->nonrecoverable_fault = false;
        ctx->auto_recovery_cnt = 0U;
        ctx->state = HYBRID_STATE_BOOT_BYPASS;
        break;
      }
      /*
       * Relay stays closed (read-only) until every stream and the vehicle are healthy again.
       * Bounded consecutive retries prevent relay chattering on persistent TX-only failures.
       * EPAS/AP faults raised during active coop remain latched until validated ignition-off.
       */
      if (ctx->nonrecoverable_fault || ((ctx->fault_mask & FSD_FAULT_FATAL_MASK) != 0U) ||
          (ctx->auto_recovery_cnt >= FSD_FAULT_MAX_AUTO_RECOVERIES) ||
          !harness_ready || !ctx->ignition_drive ||
          had_rx_break || !all_healthy || !fsd_safety_coop_fresh(&ctx->safety, now_us) ||
          !fsd_safety_arming_samples_ok(&ctx->safety) || !vehicle_ok) {
        ctx->healthy_window_active = false;
        break;
      }
      if (!ctx->healthy_window_active) {
        ctx->healthy_window_active = true;
        ctx->healthy_since_us = now_us;
      }
      if (fsd_elapsed_us(now_us, ctx->healthy_since_us) >= (FSD_FAULT_RECOVERY_HEALTHY_MS * 1000U)) {
        ctx->fault_mask = FSD_FAULT_NONE;
        ctx->healthy_window_active = false;
        ctx->auto_recovery_cnt++;
        ctx->state = HYBRID_STATE_ARMING_WAIT;
      }
      break;
    }

    default:
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
      break;
  }

  fsd_hybrid_emit_telemetry(ctx, now_us);
}
