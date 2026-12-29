#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "core/can_packet.h"
#include "core/config.h"
#include "core/safety_limits.h"
#include "core/vehicle_model.h"

#define FSD_COOP_STANDSTILL_VEGO_MPS 0.1f

typedef struct {
  float fsd_angle_last_deg;
#ifdef FSD_BLACK_PANDA
  float prev_turn_deg;
#endif
  float out_angle_last_deg;
  float angle_override_deg;
  uint8_t limit_flags;
  bool initialized;
  bool intervention_active;
  uint32_t intervention_start_us;
} FsdCoopState;

static inline void fsd_coop_reset(FsdCoopState *st, float current_angle_deg) {
  st->fsd_angle_last_deg = current_angle_deg;
#ifdef FSD_BLACK_PANDA
  st->prev_turn_deg = 0.0f;
#endif
  st->out_angle_last_deg = current_angle_deg;
  st->angle_override_deg = 0.0f;
  st->limit_flags = 0U;
  st->initialized = true;
  st->intervention_active = false;
  st->intervention_start_us = 0U;
}

/*
 * Cooperative entry: rate-limit relative to what EPAS actually received on the
 * previous frame (tx_ref_deg), never the newly arrived OEM angle.
 */
static inline void fsd_coop_reset_with_tx_ref(FsdCoopState *st, float fsd_angle_deg, float tx_ref_deg) {
  fsd_coop_reset(st, fsd_angle_deg);
  st->out_angle_last_deg = tx_ref_deg;
}

static inline float fsd_coop_override_cap_deg(const FsdHybridConfig *cfg, float v_ego_mps) {
  if (v_ego_mps <= cfg->override_cap_speeds_mps[0]) {
    return cfg->override_cap_deg[0];
  }
  const uint32_t last = FSD_OVERRIDE_CAP_POINTS - 1U;
  if (v_ego_mps >= cfg->override_cap_speeds_mps[last]) {
    return cfg->override_cap_deg[last];
  }
  for (uint32_t i = 1U; i < FSD_OVERRIDE_CAP_POINTS; i++) {
    if (v_ego_mps <= cfg->override_cap_speeds_mps[i]) {
      const float x0 = cfg->override_cap_speeds_mps[i - 1U];
      const float x1 = cfg->override_cap_speeds_mps[i];
      const float y0 = cfg->override_cap_deg[i - 1U];
      const float y1 = cfg->override_cap_deg[i];
      const float t = (v_ego_mps - x0) / (x1 - x0);
      return y0 + (t * (y1 - y0));
    }
  }
  return cfg->override_cap_deg[last];
}

static inline float fsd_coop_torque_to_angle(const FsdHybridConfig *cfg, float v_ego_mps) {
  const float torque_range = cfg->coop_max_torque_nm - cfg->deadzone_nm;
  const float max_angle = fminf(fsd_vm_angle_from_lat_accel_deg(cfg->coop_max_lat_accel_mps2, v_ego_mps),
                                FSD_MAX_STEER_ANGLE_DEG);
  return max_angle / torque_range;
}

static inline float fsd_coop_adjust_slew_for_fsd(float slew_step, float fsd_angle_step,
                                                 float override_torque, float angle_override,
                                                 float torque_range) {
  const float dir = slew_step * fsd_angle_step;
  if (dir > 0.0f) {
    /*
     * Same direction: subtract FSD overlap while growing away from 0 to avoid
     * double-counting. Never suppress centering (moving back toward 0), or a
     * same-direction FSD turn would freeze centering.
     */
    if ((slew_step * angle_override) >= 0.0f) {
      return slew_step - fsd_clampf(fsd_angle_step, -fabsf(slew_step), fabsf(slew_step));
    }
    return slew_step;
  }
  if (dir < 0.0f) {
    const float effort = fsd_clampf(fabsf(override_torque) / torque_range, 0.0f, 1.0f);
    return slew_step - (effort * fsd_angle_step);
  }
  return slew_step;
}

static inline float fsd_coop_unwind_saturation(float angle_override, float sat_error) {
  if ((angle_override * sat_error) <= 0.0f) {
    return angle_override;
  }
  return angle_override - fsd_clampf(sat_error, -fabsf(angle_override), fabsf(angle_override));
}

/*
 * Single 50 Hz cooperative steering step on top of OEM FSD steering request.
 * All angles and torques are in physical left-positive coordinates.
 */
static inline float fsd_coop_step(FsdCoopState *st, const FsdHybridConfig *cfg,
                                  float fsd_angle_deg, float driver_torque_nm,
                                  float v_ego_mps, float v_min_mps, bool returning_only) {
  if (!st->initialized) {
    fsd_coop_reset(st, fsd_angle_deg);
  }

  const float fsd_step = fsd_angle_deg - st->fsd_angle_last_deg;
  st->fsd_angle_last_deg = fsd_angle_deg;

  const float torque_range = cfg->coop_max_torque_nm - cfg->deadzone_nm;
  const float torque_to_angle = fsd_coop_torque_to_angle(cfg, v_ego_mps);
  const float max_gain = FSD_MAX_ANGLE_RATE_DEG / FSD_STEER_DT_S / torque_range;

  const float driver_dz = returning_only ? 0.0f : fsd_apply_deadzonef(driver_torque_nm, cfg->deadzone_nm);
#ifdef FSD_BLACK_PANDA
  // In the release hysteresis band, center the offset without cycling the FSM.
  returning_only = driver_dz == 0.0f;
#endif
  const float neutral_torque = (fabsf(v_ego_mps) <= FSD_COOP_STANDSTILL_VEGO_MPS)
                                 ? 0.0f : (st->angle_override_deg / torque_to_angle);
  const float override_torque = driver_dz - neutral_torque;
  const float err = driver_dz * torque_to_angle - st->angle_override_deg;
  const float away_step = fabsf(override_torque) * fminf(cfg->slew_gain_away_deg_s_nm, max_gain) * FSD_STEER_DT_S;
  const float center_step = fabsf(override_torque) * fminf(cfg->slew_gain_center_deg_s_nm, max_gain) * FSD_STEER_DT_S;
  const float down_lim = (st->angle_override_deg > 0.0f) ? center_step : away_step;
  const float up_lim = (st->angle_override_deg < 0.0f) ? center_step : away_step;
  float slew_step = fsd_clampf(err, -down_lim, up_lim);
#ifdef FSD_BLACK_PANDA
  if (!returning_only) {
    const float direction = slew_step * fsd_step;
    if (direction > 0.0f) {
      slew_step -= fsd_clampf(fsd_step, -fabsf(slew_step), fabsf(slew_step));
    } else if (direction < 0.0f) {
      slew_step -= (fabsf(override_torque) / torque_range) * fsd_step;
    }
  } else
#endif
  {
    slew_step = fsd_coop_adjust_slew_for_fsd(slew_step, fsd_step, override_torque,
                                            st->angle_override_deg, torque_range);
  }
  if (returning_only) {
    /* Planner compensation may accelerate a return, never cross zero or stall it. */
    float step = fmaxf(fabsf(slew_step), cfg->min_return_rate_deg_s * FSD_STEER_DT_S);
#ifdef FSD_BLACK_PANDA
    // Low-speed model gain otherwise leaves a large offset for seconds after release.
    step = fminf(1.0f, fmaxf(step, fabsf(err) * 0.2f));
#endif
    slew_step = fsd_clampf(err, -step, step);
  }

  st->angle_override_deg += slew_step;

  /* Enforce speed-dependent conservative override cap */
  float cap_deg = fsd_coop_override_cap_deg(cfg, v_ego_mps);
#ifdef FSD_BLACK_PANDA
  // Only taper during the last 2 m/s before the unconditional standstill handoff.
  cap_deg *= fsd_clampf((v_ego_mps - FSD_COOP_STANDSTILL_VEGO_MPS) /
                        (2.0f - FSD_COOP_STANDSTILL_VEGO_MPS), 0.0f, 1.0f);
#endif
  st->limit_flags = fabsf(st->angle_override_deg) > cap_deg ? 1U : 0U;
  st->angle_override_deg = fsd_clampf(st->angle_override_deg, -cap_deg, cap_deg);

  if (returning_only && (fabsf(st->angle_override_deg) <= cfg->return_snap_deg)) {
    st->angle_override_deg = 0.0f;
  }

  /* Synthesize output and enforce ISO 11270 vehicle-model safety bounds */
  const float raw_out = fsd_angle_deg + st->angle_override_deg;
  const float clamped_out = fsd_iso_clamp_angle_deg(raw_out, st->out_angle_last_deg, v_min_mps);

  /* Anti-windup on saturation */
  const float sat_error = raw_out - clamped_out;
  if (sat_error != 0.0f) {
    st->limit_flags |= 2U;
  }
  st->angle_override_deg = fsd_coop_unwind_saturation(st->angle_override_deg, sat_error);

  st->out_angle_last_deg = clamped_out;
  return clamped_out;
}
