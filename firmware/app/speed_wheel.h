#pragma once

#include "core/hybrid_fsm.h"

typedef struct {
  FsdCanPacket idle;
  uint32_t since_us;
  uint8_t target;
  uint16_t observed_half;
  int8_t pending;  /* Signed change in km/h awaiting DI feedback. */
  bool blocked;
} FsdSpeedWheel;

/* Called only for received Vehicle frames, never for TX receipts. */
static inline bool fsd_speed_wheel(FsdSpeedWheel *w, const FsdHybridContext *ctx,
                                   const FsdCanPacket *rx, uint8_t target_kph, FsdCanPacket *out) {
  if ((rx->bus != FSD_BUS_VEHICLE) || rx->extended || (rx->len != 8U)) {
    return false;
  }
  const uint32_t now = rx->ts_us;
  const FsdDiStateMsg *di = &ctx->last_di_state;
  const FsdRxSlot *slot = &ctx->safety.slots[FSD_RX_SLOT_DI_STATE];
  /* Only a confirmed exit from cruise releases a driver override or lost feedback lock. */
  if ((di->cruise_state == 1U) && fsd_safety_slot_valid(slot) &&
      (fsd_elapsed_us(now, slot->last_ts_us) <= slot->coop_fresh_us)) {
    *w = (FsdSpeedWheel){0};
    return false;
  }

  if (fsd_elapsed_us(now, w->idle.ts_us) > 1500000U) {
    w->idle.len = 0U;
    w->target = 0U;
  }
  if ((rx->addr == 0x3C2U) && ((rx->data[0] & 3U) == 1U)) {
    // A zero scroll count can still carry a right tilt or press. All three
    // two-bit switches must report OFF (01), including in the cached template.
    if (((rx->data[3] & 0x3FU) != 0U) || ((rx->data[1] & 0x3FU) != 0x15U)) {
      w->blocked = true;
    } else if (rx->data[0] != 0x29U || rx->data[1] != 0x55U || rx->data[2] ||
               rx->data[3] || rx->data[4] || rx->data[5] || rx->data[6] ||
               ((rx->data[7] != 0x80U) && (rx->data[7] != 0x40U))) {
      // Never copy an unrelated switch action into an outgoing event.
      w->idle.len = 0U;
    } else {
      w->idle = *rx;
    }
  }

  const uint16_t speed = di->digital_speed_half;
  const uint32_t elapsed = fsd_elapsed_us(now, w->since_us);
  if (w->pending != 0) {
    if (elapsed >= 1200000U) {
      w->blocked = true;
    } else if (speed != w->observed_half && fsd_safety_slot_valid(slot) &&
               (fsd_elapsed_us(now, slot->last_ts_us) < elapsed)) {
      /* An unexpected change may be a driver override. Never fight it. */
      if ((int)speed - (int)w->observed_half != 2 * w->pending) {
        w->blocked = true;
      }
      w->pending = 0;
      w->observed_half = speed;
    }
  } else if (w->observed_half && (speed != w->observed_half) && fsd_safety_slot_valid(slot)) {
    w->blocked = true;
  }

  const uint8_t ap = ctx->last_das_status.autopilot_state;
  if (w->blocked || !w->idle.len || (target_kph < 5U) || (target_kph > 145U) ||
      (ctx->state != HYBRID_STATE_PASSTHROUGH) || ctx->fault_mask || !ctx->harness_ready ||
      !ctx->ignition_drive || !ctx->intercept_settled || fsd_hybrid_stock_parking(ctx) ||
      (ap != FSD_AP_ACTIVE_FSD) || ctx->aeb_active ||
      ctx->last_das_ctrl.aeb_event || !ctx->last_das_status.fused_speed_limit_kph ||
      !di->speed_units_kph || (di->cruise_state != 2U) || !speed || (speed > 300U) ||
      !ctx->gear_fresh || (fsd_elapsed_us(now, ctx->gear_last_ts_us) > 100000U) ||
      (ctx->last_di_sys.gear != FSD_GEAR_D) || !ctx->last_di_sys.accel_pedal_valid ||
      ctx->last_di_sys.accel_pedal_pos_raw || ctx->last_di_speed.gas_pressed ||
      ctx->last_esp_status.brake_pressed || ctx->last_esp_b.standstill ||
      !fsd_safety_coop_fresh(&ctx->safety, now) || !fsd_safety_arming_samples_ok(&ctx->safety)) {
    w->target = 0U;
    return false;
  }
  if (w->pending) {
    return false;
  }
  if (target_kph != w->target) {
    w->target = target_kph;
    w->observed_half = speed;
    w->since_us = now;
    return false;
  }
  const int delta = (int)target_kph * 2 - (int)speed;
  if ((elapsed < 500000U) || ((delta > -2) && (delta < 2))) {
    return false;
  }
  // DI uses half-km/h units. Use a single scroll for the final <5 km/h.
  const bool tilt = (delta >= 10) || (delta <= -10);
  w->pending = (int8_t)((delta > 0 ? 1 : -1) * (tilt ? 5 : 1));
  w->since_us = now;
  *out = w->idle;
  out->ts_us = now;
  if (tilt) {
    // Right switch: OFF=01 -> ON=10 on the right (+5) or left (-5) tilt.
    out->data[1] = delta > 0 ? 0x59U : 0x56U;
  } else {
    out->data[3] = (uint8_t)w->pending & 0x3FU;
  }
  return true;
}
