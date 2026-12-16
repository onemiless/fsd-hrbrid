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
  FSD_FAULT_INVALID_CONFIG    = (1U << 7)
} FsdFaultBits;

typedef struct {
  FsdHybridConfig cfg;
  FsdSafetyMonitor safety;
  FsdCoopState coop;
  FsdTelemetryRing telem_ring;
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
  bool healthy_window_active;
  uint32_t healthy_since_us;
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
  uint32_t gear_last_ts_us;
  bool summon_active;
  bool summon_prev;
  bool cruise_enabled_prev;
  bool autopark_active;
  bool aeb_active;
  bool force_return_latch;
  bool last_0x488_modified;
  float last_out_angle_deg;
} FsdHybridContext;

static inline bool fsd_hybrid_stock_parking(const FsdHybridContext *ctx) {
  return ctx->summon_active || ctx->autopark_active;
}

static inline bool fsd_hybrid_want_relay_intercept(const FsdHybridContext *ctx) {
  return (ctx->state == HYBRID_STATE_PASSTHROUGH) ||
         (ctx->state == HYBRID_STATE_COOP_ACTIVE) ||
         (ctx->state == HYBRID_STATE_COOP_RETURNING);
}

static inline void fsd_hybrid_enter_fault(FsdHybridContext *ctx, uint32_t fault_bit) {
  ctx->fault_mask |= fault_bit;
  ctx->state = HYBRID_STATE_FAULT_BYPASS;
  ctx->force_return_latch = false;
  ctx->last_0x488_modified = false;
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
      ctx->steer_proto = ctx->seen_3bit_marker ? FSD_STEER_PROTO_THREE_BIT : FSD_STEER_PROTO_LEGACY_2BIT;
      break;
  }
}

static inline void fsd_hybrid_init(FsdHybridContext *ctx, const FsdHybridConfig *cfg) {
  memset(ctx, 0, sizeof(*ctx));
  fsd_safety_init(&ctx->safety);
  fsd_telem_ring_init(&ctx->telem_ring);
  ctx->state = HYBRID_STATE_BOOT_BYPASS;
  ctx->last_esp_b.standstill = true;
  ctx->last_di_sys.gear = FSD_GEAR_P;

  if ((cfg != NULL) && fsd_config_validate(cfg)) {
    ctx->cfg = *cfg;
  } else {
    ctx->cfg = fsd_config_default_passthrough();
    ctx->fault_mask |= FSD_FAULT_INVALID_CONFIG;
  }
  fsd_hybrid_apply_proto_override(ctx);
}

static inline FsdHostGateContext fsd_hybrid_host_gate_ctx(const FsdHybridContext *ctx, uint32_t now_us) {
  const bool gear_fresh = ctx->gear_fresh && (fsd_elapsed_us(now_us, ctx->gear_last_ts_us) <= 1000000U);
  const bool fsd_active = fsd_is_ap_active_state(ctx->last_das_status.autopilot_state) ||
                          (ctx->last_steer_ctrl.logical_ctrl_type != FSD_STEER_CTRL_NONE);
  FsdHostGateContext g = {
    .ignition_drive = ctx->ignition_drive,
    .standstill = ctx->last_esp_b.standstill && (fabsf(ctx->last_di_speed.speed_mps) <= 0.1f),
    .gear_fresh = gear_fresh,
    .gear = ctx->last_di_sys.gear,
    .fsd_active = fsd_active,
    .cruise_enabled = ctx->last_di_state.cruise_enabled,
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
  fsd_hybrid_apply_proto_override(ctx);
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
  pkt.rx_invalid_cnt = ctx->safety.rx_invalid_cnt;
  pkt.host_rejected_cnt = ctx->host_stats.rejected_cnt;
  (void)fsd_telem_ring_push(&ctx->telem_ring, &pkt);
}

static inline bool fsd_hybrid_epas_steering_disengage(const FsdHybridContext *ctx) {
  if (ctx->last_epas.hands_on_level >= 3U) {
    return true;
  }
  if (fabsf(ctx->last_epas.torque_nm) >= ctx->cfg.disengage_torque_nm) {
    return true;
  }
  if ((ctx->last_epas.eac_status == FSD_EAC_INHIBITED) && (ctx->last_epas.eac_error_code == 9U)) {
    return true;
  }
  return false;
}

static inline bool fsd_hybrid_can_coop_on_frame(const FsdHybridContext *ctx, const FsdSteeringControlMsg *sc) {
  if (ctx->cfg.enabled == 0U) {
    return false;
  }
  if (!fsd_safety_all_healthy(&ctx->safety)) {
    return false;
  }
  if (!fsd_is_ap_active_state(ctx->last_das_status.autopilot_state)) {
    return false;
  }
  if (!fsd_is_steer_ctrl_coop_eligible(sc->logical_ctrl_type)) {
    return false;
  }
  const bool epas_active = (ctx->last_epas.eac_status == FSD_EAC_ACTIVE) ||
                           (ctx->last_epas.eac_status == FSD_EAC_LKA);
  if (!epas_active || ctx->last_epas.steering_fault) {
    return false;
  }
  if (ctx->last_esp_status.brake_pressed || ctx->aeb_active || fsd_hybrid_stock_parking(ctx)) {
    return false;
  }
  if (fsd_hybrid_epas_steering_disengage(ctx)) {
    return false;
  }
  if (fabsf(ctx->last_di_speed.speed_mps) <= FSD_COOP_STANDSTILL_VEGO_MPS) {
    return false;
  }
  const float v_min = (ctx->safety.v_ego_window.count > 0U)
                        ? ctx->safety.v_ego_window.min_val
                        : ctx->last_di_speed.speed_mps;
  float max_angle_deg = 0.0f;
  float max_delta_deg = 0.0f;
  fsd_iso_angle_bounds_deg(v_min, &max_angle_deg, &max_delta_deg);
  /* Do not superimpose override when OEM FSD is already at/beyond ISO lateral accel limit */
  if (fabsf(sc->angle_deg) >= max_angle_deg) {
    return false;
  }
  return true;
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

  /* Vehicle Drive ignition (0x221 on Bus 0, consecutive counter check) */
  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_LV_POWER_STATE) && (pkt->len == 8U)) {
    FsdLvPowerStateMsg lv = {0};
    if (fsd_decode_lv_power_state(pkt, &lv)) {
      if (ctx->lv_power_seen && (lv.counter == (uint8_t)((ctx->lv_power_counter_last + 1U) & 0x0FU))) {
        ctx->ignition_drive = lv.drive_active;
        ctx->ignition_last_ts_us = pkt->ts_us;
      }
      ctx->lv_power_counter_last = lv.counter;
      ctx->lv_power_seen = true;
    }
    return;
  }

  /* Optional Bus 0 gear (0x118) for Park maintenance unlock */
  if ((pkt->bus == FSD_BUS_PARTY) && (pkt->addr == FSD_CAN_ID_DI_SYSTEM_STATUS) && (pkt->len == 8U)) {
    if (fsd_tesla_verify_checksum(pkt)) {
      (void)fsd_decode_di_system_status(pkt, &ctx->last_di_sys);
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
    if (fsd_safety_rx_check(&ctx->safety, pkt, epas.sas_qf_valid)) {
      ctx->last_epas = epas;
      if ((epas.eac_status == FSD_EAC_FAULT) || epas.steering_fault) {
        if (fsd_hybrid_want_relay_intercept(ctx)) {
          fsd_hybrid_enter_fault(ctx, FSD_FAULT_EPAS_FAULT);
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
      if (!fsd_safety_update_speeds(&ctx->safety, false, spd.speed_mps) && fsd_hybrid_want_relay_intercept(ctx)) {
        fsd_hybrid_enter_fault(ctx, FSD_FAULT_SPEED_MISMATCH);
      }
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
      if (!fsd_safety_update_speeds(&ctx->safety, true, esp.speed_mps) && fsd_hybrid_want_relay_intercept(ctx)) {
        fsd_hybrid_enter_fault(ctx, FSD_FAULT_SPEED_MISMATCH);
      }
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
      if (brk.brake_pressed && ((ctx->state == HYBRID_STATE_COOP_ACTIVE) || (ctx->state == HYBRID_STATE_COOP_RETURNING))) {
        ctx->state = HYBRID_STATE_PASSTHROUGH;
        fsd_coop_reset(&ctx->coop, ctx->last_epas.sas_deg);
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
      ctx->aeb_active = (dc.aeb_event == 1U);
      ctx->autopark_active = fsd_is_autopark_acc_state(dc.acc_state);
      if ((ctx->aeb_active || ctx->autopark_active) &&
          ((ctx->state == HYBRID_STATE_COOP_ACTIVE) || (ctx->state == HYBRID_STATE_COOP_RETURNING))) {
        ctx->state = HYBRID_STATE_PASSTHROUGH;
        fsd_coop_reset(&ctx->coop, ctx->last_epas.sas_deg);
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
      if (fsd_is_ap_fault_state(ds.autopilot_state) && fsd_hybrid_want_relay_intercept(ctx)) {
        fsd_hybrid_enter_fault(ctx, FSD_FAULT_OEM_AP_FAULT);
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

/*
 * Inline Modify-on-Forward hook called by Panda CAN RX ISR BEFORE forwarding.
 * Returns destination bus (0 or 2), or FSD_BUS_DROP (-1) when relay is closed
 * (physical direct pass-through) or packet is not forwarded.
 */
static inline int fsd_hybrid_fwd_transform(FsdHybridContext *ctx, FsdCanPacket *pkt) {
  if (!fsd_hybrid_want_relay_intercept(ctx)) {
    return FSD_BUS_DROP;
  }

  const int dest_bus = (pkt->bus == FSD_BUS_AP_PARTY) ? (int)FSD_BUS_PARTY
                     : (pkt->bus == FSD_BUS_PARTY)    ? (int)FSD_BUS_AP_PARTY
                                                      : FSD_BUS_DROP;
  if (dest_bus < 0) {
    return FSD_BUS_DROP;
  }

  /* Only Bus 2 -> Bus 0 0x488 is ever eligible for in-place modification */
  if ((pkt->bus != FSD_BUS_AP_PARTY) || (pkt->addr != FSD_CAN_ID_DAS_STEERING_CTRL) || (pkt->len != 4U)) {
    return dest_bus;
  }

  ctx->last_0x488_modified = false;

  /* Never touch a corrupt incoming 0x488 frame */
  if (!fsd_tesla_verify_checksum(pkt)) {
    return dest_bus;
  }

  FsdSteeringControlMsg sc = {0};
  if (!fsd_decode_steering_control(pkt, ctx->steer_proto, &sc)) {
    return dest_bus;
  }
  ctx->last_out_angle_deg = sc.angle_deg;

  /* Unconditional safety & eligibility check */
  if (!fsd_hybrid_can_coop_on_frame(ctx, &sc)) {
    ctx->state = HYBRID_STATE_PASSTHROUGH;
    if (!fsd_is_ap_active_state(ctx->last_das_status.autopilot_state)) {
      ctx->force_return_latch = false;
    }
    fsd_coop_reset(&ctx->coop, sc.angle_deg);
    return dest_bus;
  }

  const float torque_abs = fabsf(ctx->last_epas.torque_nm);
  const bool above_deadzone = torque_abs > ctx->cfg.deadzone_nm;

  /* Clear forced-return latch only after driver releases inside deadzone */
  if (!above_deadzone) {
    ctx->force_return_latch = false;
  }

  if (ctx->state == HYBRID_STATE_PASSTHROUGH) {
    fsd_coop_reset(&ctx->coop, sc.angle_deg);
    if (above_deadzone && !ctx->force_return_latch) {
      ctx->state = HYBRID_STATE_COOP_ACTIVE;
      ctx->coop.intervention_active = true;
      ctx->coop.intervention_start_us = pkt->ts_us;
    } else {
      return dest_bus;
    }
  } else if (ctx->state == HYBRID_STATE_COOP_ACTIVE) {
    if (!above_deadzone) {
      ctx->state = HYBRID_STATE_COOP_RETURNING;
    } else if (fsd_elapsed_us(pkt->ts_us, ctx->coop.intervention_start_us) >= (ctx->cfg.max_intervention_ms * 1000U)) {
      ctx->force_return_latch = true;
      ctx->state = HYBRID_STATE_COOP_RETURNING;
    }
  } else if (ctx->state == HYBRID_STATE_COOP_RETURNING) {
    if (above_deadzone && !ctx->force_return_latch) {
      ctx->state = HYBRID_STATE_COOP_ACTIVE;
      ctx->coop.intervention_start_us = pkt->ts_us;
    }
  }

  const bool returning_only = (ctx->state == HYBRID_STATE_COOP_RETURNING);
  const float prev_out_deg = ctx->coop.out_angle_last_deg;
  const float v_min = (ctx->safety.v_ego_window.count > 0U)
                        ? ctx->safety.v_ego_window.min_val
                        : ctx->last_di_speed.speed_mps;

  const float out_deg = fsd_coop_step(&ctx->coop, &ctx->cfg, sc.angle_deg, ctx->last_epas.torque_nm,
                                      ctx->last_di_speed.speed_mps, v_min, returning_only);

  /* Defense-in-depth independent ISO 11270 check before modifying CAN payload */
  if (!fsd_iso_verify_angle_deg(out_deg, prev_out_deg, v_min)) {
    fsd_hybrid_enter_fault(ctx, FSD_FAULT_LIMITER_VIOLATION);
    return FSD_BUS_DROP;
  }

  if (returning_only && (ctx->coop.angle_override_deg == 0.0f) && (fabsf(out_deg - sc.angle_deg) <= 0.1f)) {
    /* Return complete: leave OEM frame unmodified and enter PASSTHROUGH */
    ctx->state = HYBRID_STATE_PASSTHROUGH;
    fsd_coop_reset(&ctx->coop, sc.angle_deg);
    return dest_bus;
  }

  (void)fsd_encode_steering_angle_inplace(pkt, out_deg);
  ctx->last_out_angle_deg = out_deg;
  ctx->last_0x488_modified = true;
  return dest_bus;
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

  /* Expire Drive ignition if 0x221 goes silent for > 2 s */
  if (ctx->ignition_drive && (fsd_elapsed_us(now_us, ctx->ignition_last_ts_us) > 2000000U)) {
    ctx->ignition_drive = false;
  }

  const bool rx_fresh_ok = fsd_safety_check_timeouts(&ctx->safety, now_us);
  const bool all_healthy = rx_fresh_ok && fsd_safety_all_healthy(&ctx->safety);

  switch (ctx->state) {
    case HYBRID_STATE_BOOT_BYPASS:
      ctx->healthy_window_active = false;
      if (harness_ready && ctx->ignition_drive && ((ctx->fault_mask & FSD_FAULT_INVALID_CONFIG) == 0U)) {
        ctx->state = HYBRID_STATE_ARMING_WAIT;
      }
      break;

    case HYBRID_STATE_ARMING_WAIT: {
      if (!harness_ready || !ctx->ignition_drive) {
        ctx->healthy_window_active = false;
        ctx->state = HYBRID_STATE_BOOT_BYPASS;
        break;
      }
      if (!all_healthy) {
        ctx->healthy_window_active = false;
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
      if (oem_idle && (fsd_elapsed_us(now_us, ctx->healthy_since_us) >= (ctx->cfg.arming_healthy_ms * 1000U))) {
        ctx->state = HYBRID_STATE_PASSTHROUGH;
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
        fsd_coop_reset(&ctx->coop, 0.0f);
        break;
      }
      if (!rx_fresh_ok) {
        fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_TIMEOUT);
      } else if (!all_healthy) {
        fsd_hybrid_enter_fault(ctx, ctx->safety.speed_mismatch ? FSD_FAULT_SPEED_MISMATCH : FSD_FAULT_RX_INVALID);
      }
      break;

    case HYBRID_STATE_FAULT_BYPASS:
      /* Clear latched fault only after vehicle cleanly powers down */
      if (!ctx->ignition_drive && ((ctx->fault_mask & FSD_FAULT_INVALID_CONFIG) == 0U)) {
        ctx->fault_mask = FSD_FAULT_NONE;
        fsd_safety_init(&ctx->safety);
        ctx->healthy_window_active = false;
        ctx->state = HYBRID_STATE_BOOT_BYPASS;
      }
      break;

    default:
      fsd_hybrid_enter_fault(ctx, FSD_FAULT_RX_INVALID);
      break;
  }

  fsd_hybrid_emit_telemetry(ctx, now_us);
}
