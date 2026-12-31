#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "core/can_packet.h"
#include "core/tesla_can.h"
#include "core/vehicle_model.h"

/* ISO 11270 lateral acceleration / jerk limits */
#define FSD_ISO_LATERAL_ACCEL_MPS2 (3.0f + (9.81f * 0.06f)) /* ~3.5886 m/s^2 */
#define FSD_ISO_LATERAL_JERK_MPS3  (3.0f + (9.81f * 0.06f)) /* ~3.5886 m/s^3 */
#define FSD_STEER_FREQ_HZ          50.0f
#define FSD_STEER_DT_S             (1.0f / FSD_STEER_FREQ_HZ)
#define FSD_STEER_DT_US            20000U
#define FSD_MAX_STEER_ANGLE_DEG    360.0f
#define FSD_MAX_ANGLE_RATE_DEG     5.0f   /* deg per 20 ms frame (EPAS limit) */
#ifdef FSD_BLACK_PANDA
#define FSD_BLACK_MAX_STEER_ANGLE_DEG 359.0f
#endif
#define FSD_SPEED_MISMATCH_MAX_MPS 2.0f
#define FSD_MAX_WRONG_COUNTERS     5U
#define FSD_SAMPLE_WINDOW_LEN      6U

typedef enum {
  FSD_RX_SLOT_DAS_STEERING = 0U, /* 0x488 Bus 2, 50 Hz */
  FSD_RX_SLOT_DAS_CONTROL  = 1U, /* 0x2B9 Bus 2, 25 Hz */
  FSD_RX_SLOT_DAS_STATUS   = 2U, /* 0x39B Bus 2, 2 Hz */
  FSD_RX_SLOT_EPAS_STATUS  = 3U, /* 0x370 Bus 0, 100 Hz */
  FSD_RX_SLOT_DI_SPEED     = 4U, /* 0x257 Bus 0, 50 Hz */
  FSD_RX_SLOT_ESP_B        = 5U, /* 0x155 Bus 0, 50 Hz */
  FSD_RX_SLOT_ESP_STATUS   = 6U, /* 0x145 Bus 0, 50 Hz */
  FSD_RX_SLOT_DI_STATE     = 7U, /* 0x286 Bus 0, 10 Hz */
  FSD_RX_SLOT_COUNT        = 8U
} FsdRxSlotId;

typedef struct {
  uint16_t addr;
  uint8_t bus;
  uint8_t len;
  uint8_t max_counter;
  uint32_t timeout_us;     /* Hard RX timeout -> FAULT_BYPASS (10 Hz supervisor) */
  uint32_t coop_fresh_us;  /* Tight per-message deadline checked on every 0x488 coop decision */
  uint8_t min_samples;     /* Continuous valid samples required before arming */
  uint8_t valid_samples;   /* Consecutive valid frames (saturating), reset on any invalid frame */
  bool seen;
  bool checksum_ok;
  bool qf_ok;
  bool lagging;
  bool resync_counter;     /* True after bad checksum: accept next valid counter without double-charging */
  uint8_t last_counter;
  uint8_t wrong_counters;
  uint32_t last_ts_us;
} FsdRxSlot;

typedef struct {
  float values[FSD_SAMPLE_WINDOW_LEN];
  uint8_t count;
  float min_val;
  float max_val;
} FsdSampleWindowF;

typedef struct {
  FsdRxSlot slots[FSD_RX_SLOT_COUNT];
  FsdSampleWindowF v_ego_window;
  float v_di_mps;
  float v_esp_mps;
  bool v_di_seen;
  bool v_esp_seen;
  bool speed_mismatch;
  bool continuity_broken;  /* Latched on any gap/invalid/counter-glitch/mismatch until consumed by supervisor */
  uint32_t rx_invalid_cnt;
} FsdSafetyMonitor;

static inline void fsd_window_reset(FsdSampleWindowF *w) {
  memset(w, 0, sizeof(*w));
}

static inline void fsd_window_update(FsdSampleWindowF *w, float sample) {
  for (uint8_t i = FSD_SAMPLE_WINDOW_LEN - 1U; i > 0U; i--) {
    w->values[i] = w->values[i - 1U];
  }
  w->values[0] = sample;
  if (w->count < FSD_SAMPLE_WINDOW_LEN) {
    w->count++;
  }
  w->min_val = w->values[0];
  w->max_val = w->values[0];
  for (uint8_t i = 1U; i < w->count; i++) {
    if (w->values[i] < w->min_val) {
      w->min_val = w->values[i];
    }
    if (w->values[i] > w->max_val) {
      w->max_val = w->values[i];
    }
  }
}

static inline void fsd_safety_init(FsdSafetyMonitor *mon) {
  memset(mon, 0, sizeof(*mon));
  const struct {
    uint16_t addr;
    uint8_t bus;
    uint8_t len;
    uint8_t max_cnt;
    uint32_t timeout_us;
    uint32_t coop_fresh_us;
    uint8_t min_samples;
  } defs[FSD_RX_SLOT_COUNT] = {
    {FSD_CAN_ID_DAS_STEERING_CTRL, FSD_BUS_AP_PARTY, 4U, 15U, 1000000U, 100000U, 5U}, /* 50 Hz */
    {FSD_CAN_ID_DAS_CONTROL,       FSD_BUS_AP_PARTY, 8U,  7U, 1000000U, 200000U, 5U}, /* 25 Hz */
    {FSD_CAN_ID_DAS_STATUS,        FSD_BUS_AP_PARTY, 8U, 15U, 2000000U, 1200000U, 3U}, /* 2 Hz */
    {FSD_CAN_ID_EPAS_SYS_STATUS,   FSD_BUS_PARTY,    8U, 15U, 1000000U,  50000U, 5U}, /* 100 Hz */
    {FSD_CAN_ID_DI_SPEED,          FSD_BUS_PARTY,    8U, 15U, 1000000U, 100000U, 5U}, /* 50 Hz */
    {FSD_CAN_ID_ESP_B,             FSD_BUS_PARTY,    8U, 15U, 1000000U, 100000U, 5U}, /* 50 Hz */
    {FSD_CAN_ID_ESP_STATUS,        FSD_BUS_PARTY,    8U, 15U, 1000000U, 100000U, 5U}, /* 50 Hz */
    {FSD_CAN_ID_DI_STATE,          FSD_BUS_PARTY,    8U, 15U, 1000000U, 500000U, 3U}, /* 10 Hz */
  };
  for (uint8_t i = 0U; i < FSD_RX_SLOT_COUNT; i++) {
    mon->slots[i].addr = defs[i].addr;
    mon->slots[i].bus = defs[i].bus;
    mon->slots[i].len = defs[i].len;
    mon->slots[i].max_counter = defs[i].max_cnt;
    mon->slots[i].timeout_us = defs[i].timeout_us;
    mon->slots[i].coop_fresh_us = defs[i].coop_fresh_us;
    mon->slots[i].min_samples = defs[i].min_samples;
    mon->slots[i].checksum_ok = true;
    mon->slots[i].qf_ok = true;
  }
}

static inline int fsd_safety_find_slot(const FsdSafetyMonitor *mon, uint8_t bus, uint16_t addr, uint8_t len) {
  for (int i = 0; i < (int)FSD_RX_SLOT_COUNT; i++) {
    if ((mon->slots[i].bus == bus) && (mon->slots[i].addr == addr) && (mon->slots[i].len == len)) {
      return i;
    }
  }
  return -1;
}

static inline bool fsd_safety_slot_valid(const FsdRxSlot *slot) {
  return slot->seen && slot->checksum_ok && slot->qf_ok && !slot->lagging &&
         (slot->wrong_counters < FSD_MAX_WRONG_COUNTERS);
}

static inline bool fsd_safety_rx_check(FsdSafetyMonitor *mon, const FsdCanPacket *pkt, bool qf_ok) {
  const int idx = fsd_safety_find_slot(mon, pkt->bus, pkt->addr, pkt->len);
  if (idx < 0) {
    return true;
  }
  FsdRxSlot *slot = &mon->slots[idx];
  const bool csum_ok = fsd_tesla_verify_checksum(pkt);
  const uint8_t cnt = fsd_tesla_get_counter(pkt);

  if (!csum_ok || !qf_ok) {
    /*
     * Reject this sample only. last_ts_us stays put so sustained corruption still times out,
     * and wrong_counters escalates to a hard fault after FSD_MAX_WRONG_COUNTERS bad frames.
     * A corrupt frame's counter is untrusted (resync on next valid frame without charging twice);
     * a checksum-valid QF-invalid frame keeps counter continuity directly.
     */
    slot->checksum_ok = csum_ok;
    slot->qf_ok = qf_ok;
    if (!csum_ok) {
      slot->resync_counter = true;
    } else if (slot->seen) {
      slot->last_counter = cnt;
      slot->resync_counter = false;
    }
    if (slot->wrong_counters < FSD_MAX_WRONG_COUNTERS) {
      slot->wrong_counters++;
    }
    mon->rx_invalid_cnt++;
    slot->valid_samples = 0U;
    mon->continuity_broken = true;
    return false;
  }

  const bool gap = slot->seen && (fsd_elapsed_us(pkt->ts_us, slot->last_ts_us) > slot->coop_fresh_us);
  slot->checksum_ok = true;
  slot->qf_ok = true;
  slot->last_ts_us = pkt->ts_us;
  slot->lagging = false;

  bool cnt_ok = true;
  if (!slot->seen) {
    slot->seen = true;
    slot->last_counter = cnt;
    slot->wrong_counters = 0U;
    slot->resync_counter = false;
  } else if (slot->resync_counter) {
    /* Re-establish baseline after checksum loss without double-charging the expected skip */
    slot->last_counter = cnt;
    slot->resync_counter = false;
  } else {
    const uint8_t expected = (uint8_t)((slot->last_counter + 1U) % (slot->max_counter + 1U));
    if (cnt == expected) {
      if (slot->wrong_counters > 0U) {
        slot->wrong_counters--;
      }
    } else {
      cnt_ok = false;
      if (slot->wrong_counters < FSD_MAX_WRONG_COUNTERS) {
        slot->wrong_counters++;
      }
    }
    slot->last_counter = cnt;
  }

  const bool valid = fsd_safety_slot_valid(slot);
  if (!valid || !cnt_ok) {
    if (!valid) {
      mon->rx_invalid_cnt++;
    }
    slot->valid_samples = 0U;
    mon->continuity_broken = true;
  } else if (gap) {
    slot->valid_samples = 1U;
    mon->continuity_broken = true;
  } else if (slot->valid_samples < 255U) {
    slot->valid_samples++;
  }
  return valid;
}

static inline bool fsd_safety_update_speeds(FsdSafetyMonitor *mon, bool is_esp, float speed_mps, bool reverse) {
  if (is_esp) {
    mon->v_esp_mps = speed_mps;
    mon->v_esp_seen = true;
  } else {
    mon->v_di_mps = speed_mps;
    mon->v_di_seen = true;
    fsd_window_update(&mon->v_ego_window, speed_mps);
  }
  if (mon->v_di_seen && mon->v_esp_seen) {
    /* ESP_B reports magnitude only. Keep signed DI for telemetry and the limiter window. */
    const float comparable_di = reverse ? fabsf(mon->v_di_mps) : mon->v_di_mps;
    mon->speed_mismatch = fabsf(mon->v_esp_mps - comparable_di) > FSD_SPEED_MISMATCH_MAX_MPS;
    if (mon->speed_mismatch) {
      mon->continuity_broken = true;
    }
  }
  return !mon->speed_mismatch;
}

static inline bool fsd_safety_take_continuity_break(FsdSafetyMonitor *mon) {
  const bool broken = mon->continuity_broken;
  mon->continuity_broken = false;
  return broken;
}

/* Marks timed-out slots lagging. True only when every slot has been seen and none is lagging. */
static inline bool fsd_safety_check_timeouts(FsdSafetyMonitor *mon, uint32_t now_us) {
  bool all_ok = true;
  for (uint8_t i = 0U; i < FSD_RX_SLOT_COUNT; i++) {
    FsdRxSlot *slot = &mon->slots[i];
    if (!slot->seen) {
      all_ok = false;
      continue;
    }
    if (fsd_elapsed_us(now_us, slot->last_ts_us) > slot->timeout_us) {
      slot->lagging = true;
      slot->valid_samples = 0U;
      mon->continuity_broken = true;
    }
    if (slot->lagging) {
      all_ok = false;
    }
  }
  return all_ok;
}

/* Sustained invalid/counter errors on any slot (a single bad frame never reaches this) */
static inline bool fsd_safety_has_hard_rx_fault(const FsdSafetyMonitor *mon) {
  for (uint8_t i = 0U; i < FSD_RX_SLOT_COUNT; i++) {
    if (mon->slots[i].wrong_counters >= FSD_MAX_WRONG_COUNTERS) {
      return true;
    }
  }
  return false;
}

static inline bool fsd_safety_all_healthy(const FsdSafetyMonitor *mon) {
  if (mon->speed_mismatch) {
    return false;
  }
  for (uint8_t i = 0U; i < FSD_RX_SLOT_COUNT; i++) {
    if (!fsd_safety_slot_valid(&mon->slots[i])) {
      return false;
    }
  }
  return true;
}

/* Every critical slot valid AND received within its tight per-message coop deadline */
static inline bool fsd_safety_coop_fresh(const FsdSafetyMonitor *mon, uint32_t now_us) {
  if (mon->speed_mismatch) {
    return false;
  }
  for (uint8_t i = 0U; i < FSD_RX_SLOT_COUNT; i++) {
    const FsdRxSlot *slot = &mon->slots[i];
    if (!fsd_safety_slot_valid(slot) || (fsd_elapsed_us(now_us, slot->last_ts_us) > slot->coop_fresh_us)) {
      return false;
    }
  }
  return true;
}

/* Every critical slot has accumulated its minimum continuous healthy samples */
static inline bool fsd_safety_arming_samples_ok(const FsdSafetyMonitor *mon) {
  for (uint8_t i = 0U; i < FSD_RX_SLOT_COUNT; i++) {
    if (mon->slots[i].valid_samples < mon->slots[i].min_samples) {
      return false;
    }
  }
  return true;
}

/* ISO 11270 single-step delta & absolute angle bounds at fudged speed */
static inline void fsd_iso_angle_bounds_deg(float v_min_mps, float *max_angle_deg_out, float *max_delta_deg_out) {
  const float fudged_v = ((v_min_mps - 1.0f) > 1.0f) ? (v_min_mps - 1.0f) : 1.0f;
  const float max_curv = FSD_ISO_LATERAL_ACCEL_MPS2 / (fudged_v * fudged_v);
  const float max_angle_iso = fsd_vm_angle_from_curvature_deg(max_curv, fudged_v);
  const float max_curv_rate = FSD_ISO_LATERAL_JERK_MPS3 / (fudged_v * fudged_v);
  const float max_delta_iso = fsd_vm_angle_from_curvature_deg(max_curv_rate, fudged_v) * FSD_STEER_DT_S;

  *max_angle_deg_out = fminf(max_angle_iso, FSD_MAX_STEER_ANGLE_DEG);
  *max_delta_deg_out = fminf(max_delta_iso, FSD_MAX_ANGLE_RATE_DEG);
}

static inline float fsd_iso_clamp_angle_deg(float desired_deg, float last_deg, float v_min_mps) {
  if (!isfinite(desired_deg) || !isfinite(last_deg) || !isfinite(v_min_mps)) {
    /* Hold last finite output; the integer verifier rejects any resulting violation */
    return isfinite(last_deg) ? last_deg : 0.0f;
  }
  float max_angle_deg = 0.0f;
  float max_delta_deg = 0.0f;
  fsd_iso_angle_bounds_deg(v_min_mps, &max_angle_deg, &max_delta_deg);

  const float angle_limited = fsd_clampf(desired_deg, -max_angle_deg, max_angle_deg);
  return fsd_clampf(angle_limited, last_deg - max_delta_deg, last_deg + max_delta_deg);
}

/* Independent verifier with 0.15 deg CAN quantization tolerance (matching +1 in 0.1 deg units) */
static inline bool fsd_iso_verify_angle_deg(float cmd_deg, float last_deg, float v_min_mps) {
  if (!isfinite(cmd_deg) || !isfinite(last_deg) || !isfinite(v_min_mps)) {
    return false;
  }
  const float tol_deg = 0.15f;
  float max_angle_deg = 0.0f;
  float max_delta_deg = 0.0f;
  fsd_iso_angle_bounds_deg(v_min_mps, &max_angle_deg, &max_delta_deg);

  if (fabsf(cmd_deg) > (max_angle_deg + tol_deg)) {
    return false;
  }
  if (fabsf(cmd_deg - last_deg) > (max_delta_deg + tol_deg)) {
    return false;
  }
  return true;
}

/*
 * Exact integer CAN bounds in 0.1 deg (ISO 11270 lateral limits, +1 LSB rounding tolerance).
 * The per-frame delta scales with elapsed dt, capped at the 20 ms nominal frame so a stale
 * gap never relaxes the single-step EPAS rate limit. Returns false on dt == 0 or NaN/Inf.
 */
static inline bool fsd_iso_bounds_01deg(float v_min_mps, uint32_t dt_us,
                                        int32_t *max_angle_01deg, int32_t *max_delta_01deg) {
  if (!isfinite(v_min_mps) || (dt_us == 0U)) {
    return false;
  }
  float max_angle_deg = 0.0f;
  float max_delta_deg = 0.0f;
  fsd_iso_angle_bounds_deg(v_min_mps, &max_angle_deg, &max_delta_deg);
  const float scale = (dt_us >= FSD_STEER_DT_US) ? 1.0f : ((float)dt_us / (float)FSD_STEER_DT_US);
  *max_angle_01deg = (int32_t)(max_angle_deg * 10.0f) + 1;
  *max_delta_01deg = (int32_t)(max_delta_deg * 10.0f * scale) + 1;
  return true;
}

/* Independent verifier on the exact integer written to 0x488 vs what EPAS last received */
static inline bool fsd_iso_verify_angle_01deg(int32_t out_01deg, int32_t last_tx_01deg,
                                              uint32_t dt_us, float v_min_mps) {
  int32_t max_angle_01deg = 0;
  int32_t max_delta_01deg = 0;
  if (!fsd_iso_bounds_01deg(v_min_mps, dt_us, &max_angle_01deg, &max_delta_01deg)) {
    return false;
  }
  if ((out_01deg > max_angle_01deg) || (out_01deg < -max_angle_01deg)) {
    return false;
  }
  const int32_t step = out_01deg - last_tx_01deg;
  return (step <= max_delta_01deg) && (step >= -max_delta_01deg);
}

#ifdef FSD_BLACK_PANDA
static inline float fsd_black_epas_clamp_angle_deg(float desired_deg, float last_deg, float v_ego_raw, float handoff_step) {
  if (!isfinite(desired_deg) || !isfinite(last_deg)) {
    return isfinite(last_deg) ? last_deg : 0.0f;
  }
  const float angle_limited = fsd_clampf(desired_deg, -FSD_BLACK_MAX_STEER_ANGLE_DEG, FSD_BLACK_MAX_STEER_ANGLE_DEG);
  // Match dev-sp's 50 Hz jerk limit without changing the steady-state angle envelope.
  const float v = fmaxf(v_ego_raw, 1.0f);
  const float rate = fsd_vm_angle_from_curvature_deg(FSD_ISO_LATERAL_JERK_MPS3 / (v * v), v);
  float delta = rate * FSD_STEER_DT_S;
  // If the OEM target pulls away faster than the return can follow, close the
  // remaining gap at the dynamic rate relative to the moving target.
  if ((angle_limited - last_deg) * handoff_step > 0.0f && fabsf(handoff_step) > delta) {
    delta += fabsf(handoff_step);
  }
  delta = fminf(delta, FSD_MAX_ANGLE_RATE_DEG);
  return fsd_clampf(angle_limited, last_deg - delta, last_deg + delta);
}

/* Verification bounds include one CAN count of rounding tolerance. */
static inline bool fsd_black_epas_bounds_01deg(uint32_t dt_us, int32_t *max_angle_01deg, int32_t *max_delta_01deg) {
  if (dt_us == 0U) {
    return false;
  }
  const float scale = (dt_us >= FSD_STEER_DT_US) ? 1.0f : ((float)dt_us / (float)FSD_STEER_DT_US);
  *max_angle_01deg = (int32_t)(FSD_BLACK_MAX_STEER_ANGLE_DEG * 10.0f) + 1;
  *max_delta_01deg = (int32_t)(FSD_MAX_ANGLE_RATE_DEG * 10.0f * scale) + 1;
  return true;
}

static inline bool fsd_black_epas_verify_angle_01deg(int32_t out_01deg, int32_t last_tx_01deg, uint32_t dt_us) {
  int32_t max_angle_01deg = 0;
  int32_t max_delta_01deg = 0;
  if (!fsd_black_epas_bounds_01deg(dt_us, &max_angle_01deg, &max_delta_01deg) ||
      (out_01deg > max_angle_01deg) || (out_01deg < -max_angle_01deg)) {
    return false;
  }
  const int64_t step = (int64_t)out_01deg - last_tx_01deg;
  return (step <= max_delta_01deg) && (step >= -max_delta_01deg);
}
#endif
