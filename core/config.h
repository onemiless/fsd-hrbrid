#pragma once

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FSD_CONFIG_MAGIC 0x46534448U /* "FSDH" */
#define FSD_CONFIG_VERSION 2U
#define FSD_OVERRIDE_CAP_POINTS 5U

/* Panda-side Tesla hands-on nag mode (see core/tesla_nag.h). Mutually exclusive. */
typedef enum {
  FSD_NAG_MODE_OFF = 0U,
  FSD_NAG_MODE_KILL = 1U,
  FSD_NAG_MODE_SL = 2U
} FsdNagMode;

typedef enum {
  FSD_PROTO_OVERRIDE_AUTO = 0U,
  FSD_PROTO_OVERRIDE_LEGACY_2BIT = 1U,
  FSD_PROTO_OVERRIDE_FSD14_2BIT = 2U,
  FSD_PROTO_OVERRIDE_THREE_BIT = 3U
} FsdProtoOverride;

typedef struct {
  uint32_t magic;
  uint16_t version;
  uint8_t enabled;                /* 0 = force PASSTHROUGH (M2 bringup), 1 = allow lateral coop (M3+) */
  uint8_t force_steering_proto;   /* FsdProtoOverride */

  float deadzone_nm;              /* Driver torque deadzone (default 0.5 Nm) */
  float coop_max_torque_nm;       /* Torque corresponding to full coop authority (default 2.5 Nm) */
  float disengage_torque_nm;      /* Hard exit torque; driver wins immediately (default 4.5 Nm) */
  float coop_max_lat_accel_mps2;  /* Target lateral accel at full coop torque (default 2.0 m/s^2) */

  float slew_gain_away_deg_s_nm;  /* Slew rate gain moving away from FSD (deg/s/Nm) */
  float slew_gain_center_deg_s_nm;/* Slew rate gain returning toward FSD (deg/s/Nm) */
  float min_return_rate_deg_s;    /* Minimum finite return rate during COOP_RETURNING (deg/s) */
  float return_snap_deg;          /* Snap |override| <= return_snap_deg cleanly to 0 */

  /* Speed-dependent absolute cap on |angle_override_deg| (m/s -> deg) */
  float override_cap_speeds_mps[FSD_OVERRIDE_CAP_POINTS];
  float override_cap_deg[FSD_OVERRIDE_CAP_POINTS];

  uint32_t max_intervention_ms;   /* Safety cap on continuous intervention before forced ramp-back */
  uint32_t arming_healthy_ms;     /* Required healthy RX duration before opening relay */

  uint8_t nag_mode;               /* FsdNagMode: OFF / KILL / SL (host-synced, parked only) */
  uint8_t arm_while_ap_active;    /* 0 = open relay only while OEM idle, 1 = test: arm while AP/FSD active */
  uint8_t nag_reserved[2];        /* Must be zero; keeps the struct 4-byte aligned at 96 B */

  uint32_t crc32;                 /* IEEE 802.3 CRC32 over all preceding bytes */
} FsdHybridConfig;

static inline uint32_t fsd_crc32(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFFU;
  for (size_t i = 0U; i < len; i++) {
    crc ^= (uint32_t)data[i];
    for (uint8_t b = 0U; b < 8U; b++) {
      if ((crc & 1U) != 0U) {
        crc = (crc >> 1U) ^ 0xEDB88320U;
      } else {
        crc >>= 1U;
      }
    }
  }
  return ~crc;
}

static inline uint32_t fsd_config_compute_crc(const FsdHybridConfig *cfg) {
  return fsd_crc32((const uint8_t *)cfg, offsetof(FsdHybridConfig, crc32));
}

static inline void fsd_config_seal(FsdHybridConfig *cfg) {
  cfg->magic = FSD_CONFIG_MAGIC;
  cfg->version = FSD_CONFIG_VERSION;
  cfg->crc32 = fsd_config_compute_crc(cfg);
}

/* M3 conservative HW4 Model Y lateral coop defaults */
static inline FsdHybridConfig fsd_config_default_m3(void) {
  FsdHybridConfig cfg = {
    .magic = FSD_CONFIG_MAGIC,
    .version = FSD_CONFIG_VERSION,
    .enabled = 1U,
    .force_steering_proto = FSD_PROTO_OVERRIDE_AUTO,
    .deadzone_nm = 0.5f,
    .coop_max_torque_nm = 2.5f,
    .disengage_torque_nm = 4.5f,
    .coop_max_lat_accel_mps2 = 2.0f,
    .slew_gain_away_deg_s_nm = 125.0f,
    .slew_gain_center_deg_s_nm = 125.0f,
    .min_return_rate_deg_s = 3.0f,
    .return_snap_deg = 0.1f,
    .override_cap_speeds_mps = {0.0f, 8.333f, 16.667f, 25.0f, 33.333f},
    .override_cap_deg = {15.0f, 12.0f, 8.0f, 5.0f, 4.0f},
    .max_intervention_ms = 10000U,
    .arming_healthy_ms = 500U,
    .nag_mode = FSD_NAG_MODE_OFF,
    .arm_while_ap_active = 0U,
    .nag_reserved = {0U, 0U},
    .crc32 = 0U,
  };
  fsd_config_seal(&cfg);
  return cfg;
}

/* M2 bringup default: relay intercepts when armed, but 0x488 is strictly unmodified */
static inline FsdHybridConfig fsd_config_default_passthrough(void) {
  FsdHybridConfig cfg = fsd_config_default_m3();
  cfg.enabled = 0U;
  fsd_config_seal(&cfg);
  return cfg;
}

static inline bool fsd_config_validate(const FsdHybridConfig *cfg) {
  if (cfg == NULL) {
    return false;
  }
  if ((cfg->magic != FSD_CONFIG_MAGIC) || (cfg->version != FSD_CONFIG_VERSION)) {
    return false;
  }
  if (cfg->crc32 != fsd_config_compute_crc(cfg)) {
    return false;
  }
  if ((cfg->enabled > 1U) || (cfg->force_steering_proto > FSD_PROTO_OVERRIDE_THREE_BIT)) {
    return false;
  }
  if ((cfg->nag_mode > (uint8_t)FSD_NAG_MODE_SL) || (cfg->arm_while_ap_active > 1U)) {
    return false;
  }
  for (uint32_t i = 0U; i < 2U; i++) {
    if (cfg->nag_reserved[i] != 0U) {
      return false;
    }
  }
  /* Reject NaN/Inf before any range comparison (NaN fails every comparison silently) */
  const float scalars[] = {cfg->deadzone_nm, cfg->coop_max_torque_nm, cfg->disengage_torque_nm,
                           cfg->coop_max_lat_accel_mps2, cfg->slew_gain_away_deg_s_nm,
                           cfg->slew_gain_center_deg_s_nm, cfg->min_return_rate_deg_s, cfg->return_snap_deg};
  for (uint32_t i = 0U; i < (uint32_t)(sizeof(scalars) / sizeof(scalars[0])); i++) {
    if (!isfinite(scalars[i])) {
      return false;
    }
  }
  for (uint32_t i = 0U; i < FSD_OVERRIDE_CAP_POINTS; i++) {
    if (!isfinite(cfg->override_cap_speeds_mps[i]) || !isfinite(cfg->override_cap_deg[i])) {
      return false;
    }
  }
  if ((cfg->deadzone_nm < 0.2f) || (cfg->deadzone_nm >= cfg->coop_max_torque_nm)) {
    return false;
  }
  if ((cfg->coop_max_torque_nm > 4.0f) || (cfg->disengage_torque_nm <= cfg->coop_max_torque_nm) ||
      (cfg->disengage_torque_nm > 5.0f)) {
    return false;
  }
  if ((cfg->coop_max_lat_accel_mps2 <= 0.1f) || (cfg->coop_max_lat_accel_mps2 > 2.5f)) {
    return false;
  }
  if ((cfg->slew_gain_away_deg_s_nm <= 0.0f) || (cfg->slew_gain_away_deg_s_nm > 150.0f) ||
      (cfg->slew_gain_center_deg_s_nm <= 0.0f) || (cfg->slew_gain_center_deg_s_nm > 200.0f)) {
    return false;
  }
  if ((cfg->min_return_rate_deg_s < 0.5f) || (cfg->min_return_rate_deg_s > 60.0f) ||
      (cfg->return_snap_deg < 0.05f) || (cfg->return_snap_deg > 0.5f)) {
    return false;
  }
  for (uint32_t i = 0U; i < FSD_OVERRIDE_CAP_POINTS; i++) {
    if ((cfg->override_cap_deg[i] < 0.0f) || (cfg->override_cap_deg[i] > 45.0f)) {
      return false;
    }
    if ((i > 0U) && (cfg->override_cap_speeds_mps[i] <= cfg->override_cap_speeds_mps[i - 1U])) {
      return false;
    }
  }
  if ((cfg->max_intervention_ms < 1000U) || (cfg->max_intervention_ms > 10000U) ||
      (cfg->arming_healthy_ms < 100U) || (cfg->arming_healthy_ms > 5000U)) {
    return false;
  }
  return true;
}
