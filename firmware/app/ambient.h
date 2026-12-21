#pragma once

#include "core/hybrid_fsm.h"

#define FSD_AMBIENT_ADDR 0x679U

typedef struct {
  uint8_t day_pct, night_pct, rgb[3];
} FsdLampStyle;

typedef struct {
  FsdCanPacket lamp;
  uint32_t display_us, lighting_us;
  bool display_valid, dark, lighting_valid, low_beam;

  uint8_t alert, count;
  bool expired;
  uint32_t alert_us, session_us, last_us;
} FsdAmbient;

static inline void fsd_ambient_rx(FsdAmbient *a, const FsdCanPacket *rx) {
  if ((rx->bus != FSD_BUS_VEHICLE) || rx->extended) {
    return;
  }
  if ((rx->addr == FSD_AMBIENT_ADDR) && (rx->len == 7U)) {
    a->lamp = *rx;
  } else if ((rx->addr == 0x3DFU) && (rx->len == 8U)) {
    a->display_valid = true;
    a->display_us = rx->ts_us;
    a->dark = (rx->data[2] & 0x40U) != 0U;
  } else if ((rx->addr == 0x3F5U) && (rx->len == 8U)) {
    a->lighting_valid = true;
    a->lighting_us = rx->ts_us;
    a->low_beam = (((rx->data[3] & 0x30U) == 0x10U) || ((rx->data[3] & 0xC0U) == 0x40U)) &&
                  ((rx->data[7] & 0x20U) == 0U);
  }
}

static inline bool fsd_ambient_tick(FsdAmbient *a, const FsdLampStyle *style, const FsdHybridContext *ctx, uint32_t now_us, FsdCanPacket *out) {
  if (fsd_elapsed_us(now_us, a->lamp.ts_us) > 1000000U) {
    a->lamp.len = 0U;
  }
  a->display_valid &= fsd_elapsed_us(now_us, a->display_us) <= 2000000U;
  a->lighting_valid &= fsd_elapsed_us(now_us, a->lighting_us) <= 2000000U;

  const FsdRxSlot *slot = &ctx->safety.slots[FSD_RX_SLOT_DAS_STATUS];
  const uint8_t l = ctx->last_das_status.blindspot_left;
  const uint8_t r = ctx->last_das_status.blindspot_right;
  const bool left = (l == 1U) || (l == 2U);
  const bool right = (r == 1U) || (r == 2U);
  if ((!left && !right) || !fsd_safety_slot_valid(slot) || (slot->valid_samples == 0U) ||
      (fsd_elapsed_us(now_us, slot->last_ts_us) > slot->coop_fresh_us)) {
    a->alert = 0U;
    return false;
  }
  const uint8_t target = left ? (right ? 0xF8U : 0xA8U) : 0x50U;
  const uint8_t alert = target | (((l == 2U) || (r == 2U)) ? 2U : 1U);
  if (a->alert != alert) {
    a->alert = alert;
    a->alert_us = now_us;
    a->expired = false;
  }
  // A persistent warning must not restart after the uint32 microsecond timer wraps.
  a->expired |= fsd_elapsed_us(now_us, a->alert_us) >= 15000000U;
  if (a->expired || (a->lamp.len != 7U)) {
    return false;
  }
  const bool night = a->display_valid ? a->dark : (!a->lighting_valid || a->low_beam);
  const uint8_t pct = night ? style->night_pct : style->day_pct;
  if (pct > 100U) {
    return false;
  }
  // A change of side or severity does not replenish the independent Panda TX budget.
  const uint32_t gap = fsd_elapsed_us(now_us, a->last_us);
  if ((a->count == 0U) || (gap >= 1000000U)) {
    a->session_us = now_us;
    a->count = 0U;
  } else if ((gap < 100000U) || (a->count >= 150U) || (fsd_elapsed_us(now_us, a->session_us) >= 15000000U)) {
    return false;
  }
  a->last_us = now_us;
  a->count++;
  *out = a->lamp;
  out->ts_us = now_us;
  out->data[0] = (out->data[0] & 1U) | 2U;
  memcpy(&out->data[1], style->rgb, sizeof(style->rgb));
  out->data[4] = (out->data[4] & 0x80U) | pct;
  out->data[5] = (out->data[5] & 6U) | target;
  out->data[6] = (out->data[6] & 0xFEU) | (right ? 1U : 0U);
  return true;
}
