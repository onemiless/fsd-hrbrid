#pragma once

#include "core/hybrid_fsm.h"

typedef struct {
  FsdCanPacket idle;
  uint32_t since_us;
  uint8_t target;
  uint16_t observed_half;
  uint8_t pending;  /* Increase in km/h awaiting DI feedback. */
  bool blocked;
} FsdSpeedWheel;

// Bus 1 is independent of the Party relay. Only a healthy Black Panda may
// operate it while the OEM system still owns the unsplit steering bus.
static inline bool fsd_speed_standalone(const FsdHybridContext *ctx, uint32_t now) {
#ifdef FSD_BLACK_PANDA
  return ctx->state == HYBRID_STATE_ARMING_WAIT && ctx->healthy_window_active &&
         !ctx->vehicle_fault_seen && !ctx->safety.continuity_broken && !ctx->fault_mask &&
         fsd_elapsed_us(now, ctx->healthy_since_us) >= ctx->cfg.arming_healthy_ms * 1000U;
#else
  (void)ctx;
  (void)now;
  return false;
#endif
}

/* Called only for received Vehicle frames, never for TX receipts. */
static inline bool fsd_speed_wheel(FsdSpeedWheel *w, const FsdHybridContext *ctx,
                                   const FsdCanPacket *rx, uint8_t target_kph, bool busy, FsdCanPacket *out) {
  if ((rx->bus != FSD_BUS_VEHICLE) || rx->extended || (rx->len != 8U)) {
    return false;
  }
  const uint32_t now = rx->ts_us;
  const FsdDiStateMsg *di = &ctx->last_di_state;
  const FsdRxSlot *slot = &ctx->safety.slots[FSD_RX_SLOT_DI_STATE];
  /* Only a confirmed exit from cruise releases a driver override lock. */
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
  const uint8_t ap = ctx->last_das_status.autopilot_state;
  if (w->blocked || !w->idle.len || (target_kph < 5U) || (target_kph > 145U) ||
      (!(fsd_hybrid_want_relay_intercept(ctx) && ctx->intercept_settled) && !fsd_speed_standalone(ctx, now)) ||
      ctx->fault_mask || !ctx->harness_ready ||
      !ctx->ignition_drive || fsd_hybrid_stock_parking(ctx) ||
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
    // Require a new DI sample after TX. An unchanged setting needs a sample at or after timeout.
    const uint32_t age = fsd_elapsed_us(now, slot->last_ts_us);
    if (age >= elapsed || (speed == w->observed_half && elapsed - age < 1200000U)) {
      return false;
    }
    w->pending = 0U;
  }
  if (target_kph != w->target) {
    w->target = target_kph;
    w->since_us = now;
    return false;
  }
  const int delta = (int)target_kph * 2 - (int)speed;
  // Keep checking feedback on every frame, but send only just after native mux-1 idle.
  if (busy || (elapsed < 500000U) || (delta < 2) || (fsd_elapsed_us(now, w->idle.ts_us) > 20000U)) {
    return false;
  }
  w->observed_half = speed;
  w->pending = delta >= 10 ? 5U : 1U;
  w->since_us = now;
  *out = w->idle;
  out->ts_us = now;
  out->data[3] = w->pending;
  return true;
}
