#pragma once

/*
 * Panda-side Tesla hands-on nag handling (TeslaKillNag / TeslaSLNag).
 *
 * Pure integer C99: zero float, zero dynamic allocation, no host-OS dependency. All logic runs on
 * the Panda MCU (Dos STM32F4 / Tres STM32H7). This module only ever rewrites the FORWARDED Bus 0 ->
 * Bus 2 copy of 0x370 (EPAS3S_sysStatus); the real 0x370 that feeds fsd_hybrid_on_rx() and coop
 * steering is observed untouched before any transform runs.
 *
 * It never touches Bus 1 and never synthesizes 0x3FD (TeslaDisableDriverMonitoring); driver
 * monitoring is left entirely to the car.
 */

#include <stdbool.h>
#include <stdint.h>

#include "core/can_packet.h"
#include "core/config.h"   /* FsdNagMode */
#include "core/tesla_can.h"

/* Freshness windows. 0x39B (DAS_STATUS) is only 2 Hz on HW4, so the DAS window is 1.5 s, not 500 ms. */
#define FSD_NAG_DAS_STALE_US 1500000U
#define FSD_NAG_SPEED_STALE_US 1000000U

/* Shared fixed-point waveform constants (T2CAN Mode H Rev.4). */
#define FSD_NAG_CENTER_RAW 2050
#define FSD_NAG_RAW_MAX 0x0FFF
#define FSD_SL_PEAK_MIN 101U
#define FSD_SL_PEAK_MAX 123U
#define FSD_SL_CORR_MIN 55U
#define FSD_SL_CORR_MAX 95U
#define FSD_SL_CARRIER_MIN 10U
#define FSD_SL_CARRIER_MAX 60U
#define FSD_SL_STOCK_DEADBAND 5
#define FSD_SL_WAIT_MIN_MS 900U
#define FSD_SL_WAIT_MAX_MS 3000U
#define FSD_SL_RAMP_IN_MIN_MS 260U
#define FSD_SL_RAMP_IN_MAX_MS 520U
#define FSD_SL_INTERACT_MIN_MS 700U
#define FSD_SL_INTERACT_MAX_MS 1300U
#define FSD_SL_RAMP_OUT_MIN_MS 320U
#define FSD_SL_RAMP_OUT_MAX_MS 680U
#define FSD_SL_REFRACTORY_MIN_MS 500U
#define FSD_SL_REFRACTORY_MAX_MS 1500U
#define FSD_SL_MOVE_CONFIRM_MS 300U
#define FSD_SL_MAX_STEP_MS 100U          /* >100 ms gap between 100 Hz 0x370 frames resets motion confirm */
#define FSD_SL_CARRIER_STEP_MAX 3        /* per-frame carrier random-walk step (<= 3 raw / 10 ms) */
#define FSD_SL_MOVE_THRESH_KPH_X100 64   /* >= 0.64 kph confirms motion */
#define FSD_SL_STOP_THRESH_KPH_X100 16   /* <= 0.16 kph (or stale) pauses */
#define FSD_SL_NEG_BIAS_PCT 80U
#define FSD_SL_CORR_PROB_PCT 30U
#define FSD_SL_Q15 32768U

typedef enum {
  FSD_SL_IDLE = 0U,
  FSD_SL_WAIT = 1U,
  FSD_SL_RAMP_IN = 2U,
  FSD_SL_INTERACT = 3U,
  FSD_SL_RAMP_OUT = 4U,
  FSD_SL_REFRACTORY = 5U,
  FSD_SL_PAUSED = 6U,
  FSD_SL_RELEASE = 7U
} FsdSlPhase;

typedef struct {
  /* Tracked RX state, updated only from validated untouched frames. */
  bool das_seen;
  uint8_t das_ap_state;
  uint8_t das_hands_on_state;
  uint32_t das_ts_us;
  bool speed_seen;
  bool speed_valid;
  uint16_t speed_raw;
  uint32_t speed_ts_us;

  /* Monotonic millisecond accumulator, immune to the 71.58-min uint32 microsecond wrap. */
  uint32_t now_ms;
  uint32_t last_us;
  uint32_t us_rem;
  bool time_init;

  /* KillNag state */
  uint16_t kill_level2_base_raw;
  uint8_t kill_prev_hands_on_req;
  uint32_t kill_rng_state;

  /* SLNag state */
  uint8_t sl_phase;
  bool sl_moving_confirmed;
  uint32_t sl_phase_ms;
  uint32_t sl_move_ms;
  uint32_t sl_wait_ms;
  uint32_t sl_ramp_in_ms;
  uint32_t sl_interact_ms;
  uint32_t sl_ramp_out_ms;
  uint32_t sl_refractory_ms;
  int32_t sl_base_raw;       /* ramp-in start raw */
  int32_t sl_peak_raw;       /* interact target raw */
  int32_t sl_corr_raw;       /* correction target raw */
  int32_t sl_rampout_base;   /* ramp-out start raw */
  uint16_t sl_carrier_offset;/* active carrier offset [10..60] held smoothly across ramp-out -> refractory */
  uint16_t sl_output_raw;    /* last injected SL torque raw (0 when none) */
  bool sl_do_corr;
  uint32_t event_rng_state;
  uint32_t carrier_rng_state;
} FsdTeslaNagState;

typedef struct {
  bool inject;
  uint16_t raw;
} FsdSlResult;

static inline void fsd_tesla_nag_reset(FsdTeslaNagState *st) {
  for (uint32_t i = 0U; i < (uint32_t)sizeof(*st); i++) {
    ((uint8_t *)st)[i] = 0U;
  }
}

/* Clear SL runtime (phase, motion confirm, and tick baseline so idle gaps cannot skip confirmation). */
static inline void fsd_tesla_nag_sl_clear(FsdTeslaNagState *st) {
  st->sl_phase = (uint8_t)FSD_SL_IDLE;
  st->sl_moving_confirmed = false;
  st->sl_phase_ms = 0U;
  st->sl_move_ms = 0U;
  st->sl_do_corr = false;
  st->sl_output_raw = 0U;
  st->sl_carrier_offset = 0U;
  st->time_init = false;
  st->last_us = 0U;
  st->us_rem = 0U;
}

/* Preserve validated DAS and speed samples. A second request changes the destination
 * without restarting the release or stepping away from the last transmitted torque. */
static inline void fsd_tesla_nag_on_mode_change(FsdTeslaNagState *st, uint8_t old_mode, uint8_t new_mode) {
  if ((old_mode == new_mode) || (st->sl_phase == FSD_SL_RELEASE)) {
    return;
  }
  st->kill_prev_hands_on_req = 0U;
  if ((old_mode == FSD_NAG_MODE_SL) && (st->sl_output_raw != 0U) &&
      (st->sl_phase >= FSD_SL_WAIT) && (st->sl_phase <= FSD_SL_REFRACTORY)) {
    st->sl_rampout_base = st->sl_output_raw;
    st->sl_phase_ms = 0U;
    st->sl_phase = FSD_SL_RELEASE;
  } else {
    fsd_tesla_nag_sl_clear(st);
  }
}

static inline void fsd_tesla_nag_on_das(FsdTeslaNagState *st, uint8_t ap_state, uint8_t hands_on_state,
                                        uint32_t ts_us) {
  st->das_seen = true;
  st->das_ap_state = ap_state;
  st->das_hands_on_state = hands_on_state;
  st->das_ts_us = ts_us;
}

static inline void fsd_tesla_nag_on_speed(FsdTeslaNagState *st, uint16_t speed_raw, uint32_t ts_us) {
  st->speed_seen = true;
  st->speed_raw = speed_raw;
  st->speed_valid = (speed_raw != (uint16_t)FSD_NAG_RAW_MAX);
  st->speed_ts_us = ts_us;
}

static inline uint32_t fsd_nag_xorshift32(uint32_t *s) {
  uint32_t x = *s;
  x ^= x << 13U;
  x ^= x >> 17U;
  x ^= x << 5U;
  if (x == 0U) {
    x = 0x6D2B79F5U;
  }
  *s = x;
  return x;
}

/* Value in [0, mod). */
static inline uint32_t fsd_nag_rng(uint32_t *s, uint32_t mod) {
  return fsd_nag_xorshift32(s) % mod;
}

/* Value in [lo, hi] inclusive. */
static inline uint32_t fsd_nag_rng_range(uint32_t *s, uint32_t lo, uint32_t hi) {
  return lo + (fsd_nag_xorshift32(s) % ((hi - lo) + 1U));
}

/* Smoothstep 3x^2 - 2x^3 in Q15; x in [0, 32768] -> [0, 32768]. */
static inline uint32_t fsd_nag_smoothstep_q15(uint32_t x) {
  if (x >= FSD_SL_Q15) {
    return FSD_SL_Q15;
  }
  const uint64_t xx = (uint64_t)x;
  const uint64_t num = xx * xx * ((3U * (uint64_t)FSD_SL_Q15) - (2U * xx));
  return (uint32_t)(num / ((uint64_t)FSD_SL_Q15 * (uint64_t)FSD_SL_Q15));
}

/* Rounded + clamped linear interpolate base -> target by s (Q15); portable C99 (no negative shift). */
static inline int32_t fsd_nag_lerp_raw(int32_t base, int32_t target, uint32_t s_q15) {
  if (s_q15 >= FSD_SL_Q15) {
    return fsd_clampi(target, 0, FSD_NAG_RAW_MAX);
  }
  const int64_t scaled = (int64_t)(target - base) * (int64_t)s_q15;
  const int32_t off = (scaled >= 0) ? (int32_t)((scaled + (int64_t)(FSD_SL_Q15 / 2U)) / (int64_t)FSD_SL_Q15)
                                    : (int32_t)((scaled - (int64_t)(FSD_SL_Q15 / 2U)) / (int64_t)FSD_SL_Q15);
  return fsd_clampi(base + off, 0, FSD_NAG_RAW_MAX);
}

/* Monotonic millisecond tick, wrap-safe through fsd_elapsed_us() and widened remainder sum. */
static inline void fsd_nag_tick_time(FsdTeslaNagState *st, uint32_t now_us) {
  if (!st->time_init) {
    st->last_us = now_us;
    st->time_init = true;
    return;
  }
  const uint32_t dt_us = fsd_elapsed_us(now_us, st->last_us);
  st->last_us = now_us;
  const uint64_t total = (uint64_t)st->us_rem + (uint64_t)dt_us;
  st->now_ms += (uint32_t)(total / 1000U);
  st->us_rem = (uint32_t)(total % 1000U);
}

/* Pure carrier evaluation for a fixed offset in [FSD_SL_CARRIER_MIN, FSD_SL_CARRIER_MAX]. */
static inline uint16_t fsd_nag_carrier_eval(uint16_t source_raw, uint16_t offset) {
  const int32_t stock = (int32_t)source_raw - FSD_NAG_CENTER_RAW;
  if ((stock <= FSD_SL_STOCK_DEADBAND) && (stock >= -FSD_SL_STOCK_DEADBAND)) {
    return source_raw;
  }
  const int32_t mag = ((stock >= 0) ? stock : -stock) + (int32_t)offset;
  const int32_t out = (stock > 0) ? (FSD_NAG_CENTER_RAW - mag) : (FSD_NAG_CENTER_RAW + mag);
  return (uint16_t)fsd_clampi(out, 0, FSD_NAG_RAW_MAX);
}

/* Carrier output for WAIT / REFRACTORY: initializes in [10..60], then random-walks smoothly (<= 3 raw/frame). */
static inline uint16_t fsd_nag_carrier(FsdTeslaNagState *st, uint16_t source_raw) {
  if ((st->sl_carrier_offset < FSD_SL_CARRIER_MIN) || (st->sl_carrier_offset > FSD_SL_CARRIER_MAX)) {
    st->sl_carrier_offset =
        (uint16_t)fsd_nag_rng_range(&st->carrier_rng_state, FSD_SL_CARRIER_MIN, FSD_SL_CARRIER_MAX);
  } else {
    const int32_t delta = (int32_t)fsd_nag_rng(&st->carrier_rng_state, (uint32_t)(2 * FSD_SL_CARRIER_STEP_MAX + 1)) -
                          FSD_SL_CARRIER_STEP_MAX;
    st->sl_carrier_offset =
        (uint16_t)fsd_clampi((int32_t)st->sl_carrier_offset + delta, (int32_t)FSD_SL_CARRIER_MIN,
                             (int32_t)FSD_SL_CARRIER_MAX);
  }
  return fsd_nag_carrier_eval(source_raw, st->sl_carrier_offset);
}

static inline void fsd_nag_begin_wait(FsdTeslaNagState *st) {
  st->sl_phase = (uint8_t)FSD_SL_WAIT;
  st->sl_phase_ms = 0U;
  st->sl_wait_ms = fsd_nag_rng_range(&st->event_rng_state, FSD_SL_WAIT_MIN_MS, FSD_SL_WAIT_MAX_MS);
}

/* One SL waveform step. source_raw is the real 12-bit torsion torque from the forwarded 0x370 copy. */
static inline FsdSlResult fsd_nag_step_sl(FsdTeslaNagState *st, uint16_t source_raw, bool speed_valid,
                                          bool speed_fresh, uint16_t speed_raw, uint32_t now_us) {
  FsdSlResult res = {false, source_raw};

  if (st->event_rng_state == 0U) {
    st->event_rng_state = now_us | 1U;
    st->carrier_rng_state = now_us ^ 0x52345634U;
    if (st->carrier_rng_state == 0U) {
      st->carrier_rng_state = 0x6D2B79F5U;
    }
  }

  const uint32_t prev_ms = st->now_ms;
  fsd_nag_tick_time(st, now_us);
  const uint32_t dt_ms = st->now_ms - prev_ms;

  /* An EPAS reception gap (> 100 ms between 100 Hz frames) resets confirmation and never counts as motion. */
  if (dt_ms > FSD_SL_MAX_STEP_MS) {
    fsd_tesla_nag_sl_clear(st);
    st->sl_phase = (uint8_t)FSD_SL_PAUSED;
    st->last_us = now_us;
    st->time_init = true;
    return res;
  }

  const int32_t speed_x100 = ((int32_t)speed_raw * 8) - 4000;
  const bool moving_sample = speed_valid && speed_fresh && (speed_x100 >= FSD_SL_MOVE_THRESH_KPH_X100);
  const bool stop_sample = (!speed_valid) || (!speed_fresh) || (speed_x100 <= FSD_SL_STOP_THRESH_KPH_X100);

  if (stop_sample) {
    fsd_tesla_nag_sl_clear(st);
    st->sl_phase = (uint8_t)FSD_SL_PAUSED;
    return res;
  }
  if (!st->sl_moving_confirmed) {
    if (!moving_sample) {
      /* Intermediate speed before confirmation resets the contiguous 300 ms motion window. */
      fsd_tesla_nag_sl_clear(st);
      st->sl_phase = (uint8_t)FSD_SL_PAUSED;
      return res;
    }
    st->sl_move_ms += dt_ms;
    if (st->sl_move_ms < FSD_SL_MOVE_CONFIRM_MS) {
      st->sl_phase = (uint8_t)FSD_SL_PAUSED;
      return res;  /* passthrough until 300 ms of contiguous qualifying motion */
    }
    st->sl_moving_confirmed = true;
    st->sl_phase = (uint8_t)FSD_SL_IDLE;
  }

  st->sl_phase_ms += dt_ms;

  switch (st->sl_phase) {
    case FSD_SL_RELEASE: {
      if (st->sl_phase_ms >= FSD_SL_RAMP_OUT_MIN_MS) {
        fsd_tesla_nag_sl_clear(st);
        return res;  /* One untouched OEM frame before starting the selected mode. */
      }
      const uint32_t x = (st->sl_phase_ms * FSD_SL_Q15) / FSD_SL_RAMP_OUT_MIN_MS;
      res.inject = true;
      res.raw = (uint16_t)fsd_nag_lerp_raw(st->sl_rampout_base, source_raw, fsd_nag_smoothstep_q15(x));
      st->sl_output_raw = res.raw;
      return res;
    }

    case FSD_SL_IDLE:
    case FSD_SL_PAUSED:
      fsd_nag_begin_wait(st);
      res.inject = true;
      res.raw = fsd_nag_carrier(st, source_raw);
      st->sl_output_raw = res.raw;
      return res;

    case FSD_SL_WAIT:
      res.inject = true;
      res.raw = fsd_nag_carrier(st, source_raw);
      st->sl_output_raw = res.raw;
      if (st->sl_phase_ms >= st->sl_wait_ms) {
        st->sl_phase = (uint8_t)FSD_SL_RAMP_IN;
        st->sl_phase_ms = 0U;
        st->sl_ramp_in_ms = fsd_nag_rng_range(&st->event_rng_state, FSD_SL_RAMP_IN_MIN_MS, FSD_SL_RAMP_IN_MAX_MS);
        st->sl_base_raw = (st->sl_output_raw != 0U) ? (int32_t)st->sl_output_raw : (int32_t)source_raw;
        {
          const int32_t dir = (fsd_nag_rng(&st->event_rng_state, 100U) < FSD_SL_NEG_BIAS_PCT) ? -1 : 1;
          const int32_t peak_amp = (int32_t)fsd_nag_rng_range(&st->event_rng_state, FSD_SL_PEAK_MIN, FSD_SL_PEAK_MAX);
          const int32_t corr_amp = (int32_t)fsd_nag_rng_range(&st->event_rng_state, FSD_SL_CORR_MIN, FSD_SL_CORR_MAX);
          st->sl_peak_raw = fsd_clampi(FSD_NAG_CENTER_RAW + (dir * peak_amp), 0, FSD_NAG_RAW_MAX);
          st->sl_corr_raw = fsd_clampi(FSD_NAG_CENTER_RAW - (dir * corr_amp), 0, FSD_NAG_RAW_MAX);
          st->sl_do_corr = (fsd_nag_rng(&st->event_rng_state, 100U) < FSD_SL_CORR_PROB_PCT);
        }
      }
      return res;

    case FSD_SL_RAMP_IN: {
      const uint32_t dur = (st->sl_ramp_in_ms > 0U) ? st->sl_ramp_in_ms : 1U;
      const uint32_t e = (st->sl_phase_ms < dur) ? st->sl_phase_ms : dur;
      const uint32_t s = fsd_nag_smoothstep_q15((uint32_t)(((uint64_t)e * FSD_SL_Q15) / dur));
      res.inject = true;
      res.raw = (uint16_t)fsd_nag_lerp_raw(st->sl_base_raw, st->sl_peak_raw, s);
      st->sl_output_raw = res.raw;
      if (st->sl_phase_ms >= dur) {
        st->sl_phase = (uint8_t)FSD_SL_INTERACT;
        st->sl_phase_ms = 0U;
        st->sl_interact_ms = fsd_nag_rng_range(&st->event_rng_state, FSD_SL_INTERACT_MIN_MS, FSD_SL_INTERACT_MAX_MS);
      }
      return res;
    }

    case FSD_SL_INTERACT: {
      int32_t out = st->sl_peak_raw;
      const uint32_t corr_start = (st->sl_interact_ms * 65U) / 100U;
      if (st->sl_do_corr && (st->sl_phase_ms > corr_start) && (corr_start < st->sl_interact_ms)) {
        const uint32_t corr_dur = st->sl_interact_ms - corr_start;
        const uint32_t corr_e = ((st->sl_phase_ms - corr_start) < corr_dur) ? (st->sl_phase_ms - corr_start) : corr_dur;
        const uint32_t s = fsd_nag_smoothstep_q15((uint32_t)(((uint64_t)corr_e * FSD_SL_Q15) / corr_dur));
        out = fsd_nag_lerp_raw(st->sl_peak_raw, st->sl_corr_raw, s);
      }
      res.inject = true;
      res.raw = (uint16_t)out;
      st->sl_output_raw = res.raw;
      if (st->sl_phase_ms >= st->sl_interact_ms) {
        st->sl_phase = (uint8_t)FSD_SL_RAMP_OUT;
        st->sl_phase_ms = 0U;
        st->sl_ramp_out_ms = fsd_nag_rng_range(&st->event_rng_state, FSD_SL_RAMP_OUT_MIN_MS, FSD_SL_RAMP_OUT_MAX_MS);
        st->sl_rampout_base = st->sl_do_corr ? st->sl_corr_raw : st->sl_peak_raw;
        /* Sample one carrier offset and track it dynamically through RAMP_OUT into REFRACTORY. */
        st->sl_carrier_offset =
            (uint16_t)fsd_nag_rng_range(&st->carrier_rng_state, FSD_SL_CARRIER_MIN, FSD_SL_CARRIER_MAX);
      }
      return res;
    }

    case FSD_SL_RAMP_OUT: {
      const uint32_t dur = (st->sl_ramp_out_ms > 0U) ? st->sl_ramp_out_ms : 1U;
      const uint32_t e = (st->sl_phase_ms < dur) ? st->sl_phase_ms : dur;
      const uint32_t s = fsd_nag_smoothstep_q15((uint32_t)(((uint64_t)e * FSD_SL_Q15) / dur));
      const int32_t target = (int32_t)fsd_nag_carrier_eval(source_raw, st->sl_carrier_offset);
      res.inject = true;
      res.raw = (uint16_t)fsd_nag_lerp_raw(st->sl_rampout_base, target, s);
      st->sl_output_raw = res.raw;
      if (st->sl_phase_ms >= dur) {
        st->sl_phase = (uint8_t)FSD_SL_REFRACTORY;
        st->sl_phase_ms = 0U;
        st->sl_refractory_ms =
            fsd_nag_rng_range(&st->event_rng_state, FSD_SL_REFRACTORY_MIN_MS, FSD_SL_REFRACTORY_MAX_MS);
      }
      return res;
    }

    case FSD_SL_REFRACTORY:
      res.inject = true;
      /* Reuse the ramp-out carrier offset verbatim on entry (sl_phase_ms <= dt_ms), then smooth-walk. */
      res.raw = (st->sl_phase_ms <= dt_ms)
                    ? fsd_nag_carrier_eval(source_raw, st->sl_carrier_offset)
                    : fsd_nag_carrier(st, source_raw);
      st->sl_output_raw = res.raw;
      if (st->sl_phase_ms >= st->sl_refractory_ms) {
        fsd_nag_begin_wait(st);
      }
      return res;

    default:
      st->sl_phase = (uint8_t)FSD_SL_IDLE;
      return res;
  }
}

/*
 * Rewrite the forwarded Bus 0 -> Bus 2 copy of 0x370 for the active nag mode. Returns true when the
 * packet was modified (OEM rolling counter preserved, checksum resealed), false to forward untouched.
 */
static inline bool fsd_tesla_nag_transform_0x370(FsdTeslaNagState *st, uint8_t nag_mode, FsdCanPacket *pkt) {
  if (st->sl_phase == FSD_SL_RELEASE) {
    nag_mode = FSD_NAG_MODE_SL;  /* Retain every SL injection guard through the last release frame. */
  }
  if (nag_mode == (uint8_t)FSD_NAG_MODE_OFF) {
    st->kill_prev_hands_on_req = 0U;
    fsd_tesla_nag_sl_clear(st);
    return false;
  }
  if ((pkt->extended != 0U) || (pkt->bus != FSD_BUS_PARTY) || (pkt->addr != FSD_CAN_ID_EPAS_SYS_STATUS) ||
      (pkt->len != 8U) || !fsd_tesla_verify_checksum(pkt)) {
    st->kill_prev_hands_on_req = 0U;
    fsd_tesla_nag_sl_clear(st);
    return false;
  }

  const uint8_t hands_on_level = (uint8_t)((pkt->data[4] >> 6U) & 0x03U);
  if (hands_on_level != 0U) {
    st->kill_prev_hands_on_req = 0U;
    fsd_tesla_nag_sl_clear(st);
    return false;
  }

  const bool das_fresh = st->das_seen && (fsd_elapsed_us(pkt->ts_us, st->das_ts_us) <= FSD_NAG_DAS_STALE_US);
  if (!das_fresh || !fsd_is_ap_active_state(st->das_ap_state)) {
    st->kill_prev_hands_on_req = 0U;
    fsd_tesla_nag_sl_clear(st);
    return false;
  }

  const uint8_t hands_on_req = st->das_hands_on_state;
  if ((hands_on_req < 2U) || (hands_on_req > 4U)) {
    st->kill_prev_hands_on_req = 0U;
    fsd_tesla_nag_sl_clear(st);
    return false;
  }

  uint16_t out_raw;
  if (nag_mode == (uint8_t)FSD_NAG_MODE_KILL) {
    if (st->kill_rng_state == 0U) {
      st->kill_rng_state = pkt->ts_us | 1U;
    }
    if (hands_on_req == 2U) {
      if ((st->kill_prev_hands_on_req != 2U) || (st->kill_level2_base_raw == 0U)) {
        st->kill_level2_base_raw = (uint16_t)(2151U + fsd_nag_rng(&st->kill_rng_state, 23U));
      }
      const int32_t t = (int32_t)st->kill_level2_base_raw + (int32_t)fsd_nag_rng(&st->kill_rng_state, 5U) - 2;
      out_raw = (uint16_t)fsd_clampi(t, 0, FSD_NAG_RAW_MAX);
    } else {
      out_raw = (uint16_t)(2276U + fsd_nag_rng(&st->kill_rng_state, 5U));
    }
    st->kill_prev_hands_on_req = hands_on_req;
    fsd_tesla_nag_sl_clear(st);
  } else {  /* FSD_NAG_MODE_SL */
    st->kill_prev_hands_on_req = 0U;
    const uint16_t source_raw = (uint16_t)(((uint16_t)(pkt->data[2] & 0x0FU) << 8U) | pkt->data[3]);
    const bool speed_fresh = st->speed_seen &&
                             (fsd_elapsed_us(pkt->ts_us, st->speed_ts_us) <= FSD_NAG_SPEED_STALE_US);
    const FsdSlResult r = fsd_nag_step_sl(st, source_raw, st->speed_valid, speed_fresh, st->speed_raw, pkt->ts_us);
    if (!r.inject) {
      return false;
    }
    out_raw = r.raw;
  }

  /* Preserve the OEM rolling counter verbatim (inline relay forwarding has no duplicate original). */
  pkt->data[2] = (uint8_t)((pkt->data[2] & 0xF0U) | ((out_raw >> 8U) & 0x0FU));
  pkt->data[3] = (uint8_t)(out_raw & 0xFFU);
  pkt->data[4] = (uint8_t)((pkt->data[4] & 0x3FU) | 0x40U);  /* EPAS3S_handsOnLevel = 1 */
  pkt->data[7] = fsd_tesla_compute_checksum(pkt);
  return true;
}
