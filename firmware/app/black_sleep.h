#pragma once

#include "firmware/app/hybrid_bridge.h"

typedef struct {
  uint32_t rx, window_rx;
  uint16_t silent_ticks;
  uint8_t ticks, quiet_seconds;
  bool off;
} FsdBlackSleep;

// The live 0x221 validity expires after one second. Remember only a confirmed
// shutdown during this uninterrupted bypass, never infer it from a CAN timeout.
static inline bool fsd_black_sleep_tick(FsdBlackSleep *s, const FsdFw *fw, bool ignition_line) {
  const FsdHybridContext *ctx = &fw->ctx;
  const uint32_t rx = fw->can_rx_cnt[0] + fw->can_rx_cnt[1] + fw->can_rx_cnt[2];
  if (ignition_line || ctx->ignition_drive || ctx->state != HYBRID_STATE_BOOT_BYPASS ||
      ctx->fault_mask || fw->relay_engaged || fw->hal.relay_driven() || !fw->can_ready ||
      fw->harness_status == FSD_FW_HARNESS_NC || fw->vehicle_active || fw->vehicle_failed ||
      (ctx->gear_fresh && ctx->last_di_sys.gear != FSD_GEAR_P)) {
    *s = (FsdBlackSleep){0};
    return false;
  }
  if (!s->off) {
    s->off = ctx->lv_power_valid && ctx->ignition_off_confirmed;
    s->rx = s->window_rx = rx;
    return false;
  }
  const uint32_t frames = rx - s->window_rx;
  if (rx != s->rx) { s->silent_ticks = 0U; }
  else if (s->silent_ticks < 60U * FSD_FW_TICKS_PER_S) { ++s->silent_ticks; }
  s->rx = rx;
  if (++s->ticks == FSD_FW_TICKS_PER_S) {
    if (frames >= 5U) { s->quiet_seconds = 0U; }
    else if (s->quiet_seconds < 180U) { ++s->quiet_seconds; }
    s->ticks = 0U;
    s->window_rx = rx;
  }
  return (s->silent_ticks >= 60U * FSD_FW_TICKS_PER_S || s->quiet_seconds >= 180U) &&
         frames < 5U && fsd_black_settings_status(fw) == 0U;
}
