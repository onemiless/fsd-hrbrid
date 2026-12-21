#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <math.h>

#include "core/can_packet.h"

/* Tesla Model 3/Y Party CAN message IDs */
#define FSD_CAN_ID_DI_AUTONOMY_HEALTH 0x054U /* 3-bit steering firmware marker on Bus 0 */
#define FSD_CAN_ID_DI_SYSTEM_STATUS   0x118U /* Bus 0: gear, pedal pos (100 Hz) */
#define FSD_CAN_ID_ESP_STATUS         0x145U /* Bus 0: driver brake apply (50 Hz) */
#define FSD_CAN_ID_ESP_B              0x155U /* Bus 0: redundant speed, standstill (50 Hz) */
#define FSD_CAN_ID_LV_POWER_STATE     0x221U /* Bus 0: drive power state (10 Hz) */
#define FSD_CAN_ID_DI_SPEED           0x257U /* Bus 0: vehicle speed, gas pressed (50 Hz) */
#define FSD_CAN_ID_APS_EAC_MONITOR    0x27DU /* Bus 2: EAC allow heartbeat (10 Hz) */
#define FSD_CAN_ID_DI_STATE           0x286U /* Bus 0: cruiseState, autoparkState/Summon (10 Hz) */
#define FSD_CAN_ID_DAS_CONTROL        0x2B9U /* Bus 2: longitudinal accState, aebEvent, accel env (25 Hz) */
#define FSD_CAN_ID_UI_WARNING         0x311U /* Bus 0: blinkers, buckle, doors (10 Hz) */
#define FSD_CAN_ID_EPAS_SYS_STATUS    0x370U /* Bus 0: SAS, torsion torque, handsOn, eacStatus (100 Hz) */
#define FSD_CAN_ID_DAS_STATUS         0x39BU /* Bus 2: autopilotState, ALC, handsOn, blindspot (2 Hz) */
#define FSD_CAN_ID_DAS_STEERING_CTRL  0x488U /* Bus 2: steering angle request & ctrl type (50 Hz) */
#define FSD_CAN_ID_DAS_REDUNDANT_BRK  0x489U /* 3-bit steering firmware marker on Bus 2 */

#define FSD_KPH_TO_MS (1.0f / 3.6f)
#define FSD_STEERING_ZERO_RAW 16384
#define FSD_EPAS_SAS_ZERO_RAW 8192
#define FSD_EPAS_TORQUE_ZERO_RAW 2050

/*
 * UNKNOWN (0) until positively fingerprinted (0x489 Bus 2 / 0x054 Bus 0 -> THREE_BIT)
 * or forced by config. 0x488 is never modified while UNKNOWN.
 * Values 1..3 match FsdProtoOverride.
 */
typedef enum {
  FSD_STEER_PROTO_UNKNOWN = 0U,
  FSD_STEER_PROTO_LEGACY_2BIT = 1U,
  FSD_STEER_PROTO_FSD14_2BIT = 2U,
  FSD_STEER_PROTO_THREE_BIT = 3U
} FsdSteerProtocol;

/* Logical steering control type after normalizing 2-bit / FSD14 / 3-bit */
typedef enum {
  FSD_STEER_CTRL_NONE = 0U,
  FSD_STEER_CTRL_ANGLE_CONTROL = 1U,
  FSD_STEER_CTRL_LANE_KEEP_ASSIST = 2U,
  FSD_STEER_CTRL_EMERGENCY_LANE_KEEP = 3U,
  FSD_STEER_CTRL_FSD = 4U
} FsdSteerCtrlType;

/* 0x39B DAS_autopilotState */
typedef enum {
  FSD_AP_DISABLED = 0U,
  FSD_AP_UNAVAILABLE = 1U,
  FSD_AP_AVAILABLE = 2U,
  FSD_AP_ACTIVE_NOMINAL = 3U,
  FSD_AP_ACTIVE_RESTRICTED = 4U,
  FSD_AP_ACTIVE_NAV = 5U,
  FSD_AP_ACTIVE_FSD = 6U,
  FSD_AP_ABORTING = 8U,
  FSD_AP_ABORTED = 9U,
  FSD_AP_FAULT = 14U,
  FSD_AP_SNA = 15U
} FsdAutopilotState;

/* 0x370 EPAS3S_eacStatus */
typedef enum {
  FSD_EAC_INHIBITED = 0U,
  FSD_EAC_AVAILABLE = 1U,
  FSD_EAC_ACTIVE = 2U,
  FSD_EAC_FAULT = 3U,
  FSD_EAC_LKA = 4U,
  FSD_EAC_ELK = 5U
} FsdEacStatus;

/* 0x118 DI_gear */
typedef enum {
  FSD_GEAR_INVALID = 0U,
  FSD_GEAR_P = 1U,
  FSD_GEAR_R = 2U,
  FSD_GEAR_N = 3U,
  FSD_GEAR_D = 4U,
  FSD_GEAR_SNA = 7U
} FsdGear;

typedef struct {
  float angle_deg;        /* Physical left-positive angle (deg) */
  int32_t angle_can_01deg;/* Raw signed CAN value = raw - 16384 (right-positive, 0.1 deg) */
  uint8_t raw_ctrl_type;
  uint8_t logical_ctrl_type; /* FsdSteerCtrlType */
  uint8_t haptic;
  uint8_t counter;
} FsdSteeringControlMsg;

typedef struct {
  float sas_deg;          /* Physical left-positive steering angle (deg) */
  int32_t sas_can_01deg;  /* Raw signed CAN value = raw - 8192 (right-positive, 0.1 deg) */
  float torque_nm;        /* Physical left-positive driver torque (Nm) */
  int32_t torque_can_cnm; /* Raw signed CAN value = raw - 2050 (right-positive, 0.01 Nm) */
  uint8_t hands_on_level;
  uint8_t eac_status;
  uint8_t eac_error_code;
  bool steering_fault;
  bool sas_qf_valid;
  uint8_t counter;
} FsdEpasStatusMsg;

typedef struct {
  float set_speed_kph;
  float accel_min_mps2;
  float accel_max_mps2;
  uint8_t acc_state;
  uint8_t aeb_event;
  uint8_t counter;
} FsdDasControlMsg;

typedef struct {
  uint8_t autopilot_state;
  uint8_t auto_lane_change_state;
  uint8_t hands_on_state;
  uint8_t blindspot_left;
  uint8_t blindspot_right;
  uint8_t fused_speed_limit_kph; /* 0 when NONE/SNA (raw 0, 30, 31) */
  uint8_t counter;
} FsdDasStatusMsg;

typedef struct {
  float speed_mps;
  bool gas_pressed;
  uint8_t counter;
} FsdDiSpeedMsg;

typedef struct {
  float speed_mps;
  bool wheel_speeds_qf;
  bool standstill;
  uint8_t counter;
} FsdEspBMsg;

typedef struct {
  uint8_t driver_brake_apply;
  bool brake_pressed;
  bool qf_valid;
  uint8_t counter;
} FsdEspStatusMsg;

typedef struct {
  uint8_t cruise_state;
  uint8_t autopark_state;
  bool cruise_enabled;
  bool summon_now;
  uint16_t digital_speed_half; /* DI_digitalSpeed, 0.5 display units */
  bool speed_units_kph;   /* DI_speedUnits (bit 24): 0 = MPH, 1 = KPH */
  uint8_t counter;
} FsdDiStateMsg;

typedef struct {
  uint8_t gear;
  uint8_t accel_pedal_pos_raw;
  bool accel_pedal_valid;     /* false when raw == 255 (SNA) */
  float accel_pedal_pos_pct;  /* DI_accelPedalPos 0.4 %/bit; 0 when SNA */
  uint8_t counter;
} FsdDiSystemStatusMsg;

typedef struct {
  bool left_blinker;
  bool right_blinker;
  bool seatbelt_unlatched;
  bool door_open;
  uint8_t counter;
} FsdUiWarningMsg;

typedef struct {
  uint8_t power_state;
  bool drive_active;
  uint8_t counter;
} FsdLvPowerStateMsg;

static inline int fsd_tesla_checksum_byte(uint16_t addr) {
  switch (addr) {
    case FSD_CAN_ID_EPAS_SYS_STATUS:
    case FSD_CAN_ID_DAS_CONTROL:
    case FSD_CAN_ID_ESP_B:
    case FSD_CAN_ID_DAS_STATUS:
    case FSD_CAN_ID_LV_POWER_STATE:
      return 7;
    case FSD_CAN_ID_DAS_STEERING_CTRL:
      return 3;
    case FSD_CAN_ID_APS_EAC_MONITOR:
      return 2;
    case FSD_CAN_ID_DI_SPEED:
    case FSD_CAN_ID_ESP_STATUS:
    case FSD_CAN_ID_DI_STATE:
    case FSD_CAN_ID_UI_WARNING:
    case FSD_CAN_ID_DI_SYSTEM_STATUS:
      return 0;
    default:
      return -1;
  }
}

static inline uint8_t fsd_tesla_compute_checksum(const FsdCanPacket *pkt) {
  const int cbyte = fsd_tesla_checksum_byte(pkt->addr);
  if ((cbyte < 0) || ((uint8_t)cbyte >= pkt->len)) {
    return 0U;
  }
  uint8_t sum = (uint8_t)((pkt->addr & 0xFFU) + ((pkt->addr >> 8U) & 0xFFU));
  for (uint8_t i = 0U; i < pkt->len; i++) {
    if ((int)i != cbyte) {
      sum = (uint8_t)(sum + pkt->data[i]);
    }
  }
  return sum;
}

static inline bool fsd_tesla_verify_checksum(const FsdCanPacket *pkt) {
  const int cbyte = fsd_tesla_checksum_byte(pkt->addr);
  if ((cbyte < 0) || ((uint8_t)cbyte >= pkt->len)) {
    return false;
  }
  return pkt->data[cbyte] == fsd_tesla_compute_checksum(pkt);
}

static inline uint8_t fsd_tesla_get_counter(const FsdCanPacket *pkt) {
  switch (pkt->addr) {
    case FSD_CAN_ID_DAS_CONTROL:
      return (uint8_t)(pkt->data[6] >> 5U);
    case FSD_CAN_ID_DAS_STEERING_CTRL:
      return (uint8_t)(pkt->data[2] & 0x0FU);
    case FSD_CAN_ID_DI_SPEED:
    case FSD_CAN_ID_ESP_STATUS:
    case FSD_CAN_ID_DI_STATE:
    case FSD_CAN_ID_UI_WARNING:
    case FSD_CAN_ID_DI_SYSTEM_STATUS:
      return (uint8_t)(pkt->data[1] & 0x0FU);
    case FSD_CAN_ID_ESP_B:
    case FSD_CAN_ID_DAS_STATUS:
    case FSD_CAN_ID_LV_POWER_STATE:
      return (uint8_t)(pkt->data[6] >> 4U);
    case FSD_CAN_ID_EPAS_SYS_STATUS:
      return (uint8_t)(pkt->data[6] & 0x0FU);
    default:
      return 0U;
  }
}

static inline uint8_t fsd_tesla_max_counter(uint16_t addr) {
  if (addr == FSD_CAN_ID_DAS_CONTROL) {
    return 7U;
  }
  return 15U;
}

static inline bool fsd_is_ap_active_state(uint8_t ap_state) {
  return (ap_state >= FSD_AP_ACTIVE_NOMINAL) && (ap_state <= FSD_AP_ACTIVE_FSD);
}

static inline bool fsd_is_ap_fault_state(uint8_t ap_state) {
  return (ap_state == FSD_AP_FAULT) || (ap_state == FSD_AP_SNA);
}

static inline bool fsd_is_autopark_acc_state(uint8_t acc_state) {
  return (acc_state == 5U) || (acc_state == 6U) || (acc_state == 9U) || (acc_state == 11U);
}

static inline bool fsd_is_steer_ctrl_coop_eligible(uint8_t logical_ctrl_type) {
  /* Never modify NONE (0) or EMERGENCY_LANE_KEEP (3) */
  return (logical_ctrl_type == FSD_STEER_CTRL_ANGLE_CONTROL) ||
         (logical_ctrl_type == FSD_STEER_CTRL_LANE_KEEP_ASSIST) ||
         (logical_ctrl_type == FSD_STEER_CTRL_FSD);
}

static inline uint8_t fsd_normalize_steer_ctrl_type(FsdSteerProtocol proto, uint8_t raw_type) {
  if (proto == FSD_STEER_PROTO_UNKNOWN) {
    /* Ambiguous width: never classify as ANGLE_CONTROL; any nonzero value means OEM active */
    if (raw_type == 0U) {
      return FSD_STEER_CTRL_NONE;
    }
    if (raw_type == 3U) {
      return FSD_STEER_CTRL_EMERGENCY_LANE_KEEP;
    }
    return (raw_type > 3U) ? FSD_STEER_CTRL_FSD : FSD_STEER_CTRL_LANE_KEEP_ASSIST;
  }
  if (proto == FSD_STEER_PROTO_FSD14_2BIT) {
    if (raw_type == 1U) {
      return FSD_STEER_CTRL_LANE_KEEP_ASSIST;
    }
    if (raw_type == 2U) {
      return FSD_STEER_CTRL_ANGLE_CONTROL;
    }
  }
  return raw_type;
}

static inline bool fsd_decode_steering_control(const FsdCanPacket *pkt, FsdSteerProtocol proto, FsdSteeringControlMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_DAS_STEERING_CTRL) || (pkt->len != 4U)) {
    return false;
  }
  const int32_t raw_angle = (int32_t)((((uint32_t)pkt->data[0] & 0x7FU) << 8U) | (uint32_t)pkt->data[1]);
  const int32_t can_01deg = raw_angle - FSD_STEERING_ZERO_RAW;
  /* UNKNOWN reads the 3-bit superset field (bits 7..5) so 3-bit values > 3 are never aliased */
  const uint8_t raw_type = ((proto == FSD_STEER_PROTO_THREE_BIT) || (proto == FSD_STEER_PROTO_UNKNOWN))
                             ? (uint8_t)((pkt->data[2] >> 5U) & 0x07U)
                             : (uint8_t)((pkt->data[2] >> 6U) & 0x03U);
  out->angle_can_01deg = can_01deg;
  out->angle_deg = -0.1f * (float)can_01deg;
  out->raw_ctrl_type = raw_type;
  out->logical_ctrl_type = fsd_normalize_steer_ctrl_type(proto, raw_type);
  out->haptic = (uint8_t)((pkt->data[0] >> 7U) & 0x01U);
  out->counter = (uint8_t)(pkt->data[2] & 0x0FU);
  return true;
}

/* Physical left-positive angle in 0.1 deg units carried by a 0x488 payload */
static inline int32_t fsd_steering_phys_01deg(const FsdCanPacket *pkt) {
  const int32_t raw_angle = (int32_t)((((uint32_t)pkt->data[0] & 0x7FU) << 8U) | (uint32_t)pkt->data[1]);
  return FSD_STEERING_ZERO_RAW - raw_angle;
}

/* Round finite physical deg to 0.1 deg units; caller guarantees isfinite() and |deg| < 3276.7 */
static inline int32_t fsd_deg_to_01deg(float deg) {
  const float f = deg * 10.0f;
  return (int32_t)((f >= 0.0f) ? (f + 0.5f) : (f - 0.5f));
}

/*
 * Modify ONLY DAS_steeringAngleRequest and DAS_steeringControlChecksum in-place.
 * phys_01deg is the exact physical left-positive request in 0.1 deg units.
 * Preserves haptic bit, ctrl_type bits (2-bit or 3-bit), and rolling 4-bit counter verbatim.
 */
static inline bool fsd_encode_steering_01deg_inplace(FsdCanPacket *pkt, int32_t phys_01deg) {
  if ((pkt->addr != FSD_CAN_ID_DAS_STEERING_CTRL) || (pkt->len != 4U) || (pkt->extended != 0U)) {
    return false;
  }
  const int32_t raw_angle = FSD_STEERING_ZERO_RAW - phys_01deg;
  if ((raw_angle < 0) || (raw_angle > 32767)) {
    return false;
  }
  pkt->data[0] = (uint8_t)((pkt->data[0] & 0x80U) | (((uint32_t)raw_angle >> 8U) & 0x7FU));
  pkt->data[1] = (uint8_t)((uint32_t)raw_angle & 0xFFU);
  pkt->data[3] = fsd_tesla_compute_checksum(pkt);
  return true;
}

static inline bool fsd_encode_steering_angle_inplace(FsdCanPacket *pkt, float phys_angle_deg) {
  if (!isfinite(phys_angle_deg) || (fabsf(phys_angle_deg) > 1638.4f)) {
    return false;
  }
  return fsd_encode_steering_01deg_inplace(pkt, fsd_deg_to_01deg(phys_angle_deg));
}

static inline bool fsd_decode_epas_status(const FsdCanPacket *pkt, FsdEpasStatusMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_EPAS_SYS_STATUS) || (pkt->len != 8U)) {
    return false;
  }
  const int32_t raw_sas = (int32_t)((((uint32_t)pkt->data[4] & 0x3FU) << 8U) | (uint32_t)pkt->data[5]);
  const int32_t can_sas_01deg = raw_sas - FSD_EPAS_SAS_ZERO_RAW;
  const int32_t raw_tq = (int32_t)((((uint32_t)pkt->data[2] & 0x0FU) << 8U) | (uint32_t)pkt->data[3]);
  const int32_t can_tq_cnm = raw_tq - FSD_EPAS_TORQUE_ZERO_RAW;

  out->sas_can_01deg = can_sas_01deg;
  out->sas_deg = -0.1f * (float)can_sas_01deg;
  out->torque_can_cnm = can_tq_cnm;
  out->torque_nm = -0.01f * (float)can_tq_cnm;
  out->hands_on_level = (uint8_t)((pkt->data[4] >> 6U) & 0x03U);
  out->eac_status = (uint8_t)((pkt->data[6] >> 5U) & 0x07U);
  out->eac_error_code = (uint8_t)((pkt->data[2] >> 4U) & 0x0FU);
  out->steering_fault = ((pkt->data[0] >> 2U) & 0x01U) != 0U;
  out->sas_qf_valid = ((pkt->data[0] >> 4U) & 0x01U) != 0U;
  out->counter = (uint8_t)(pkt->data[6] & 0x0FU);
  return true;
}

static inline bool fsd_decode_das_control(const FsdCanPacket *pkt, FsdDasControlMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_DAS_CONTROL) || (pkt->len != 8U)) {
    return false;
  }
  const uint16_t raw_set_speed = (uint16_t)((uint16_t)pkt->data[0] | (((uint16_t)pkt->data[1] & 0x0FU) << 8U));
  const uint16_t raw_accel_min = (uint16_t)((((uint16_t)pkt->data[5] & 0x0FU) << 5U) | ((uint16_t)pkt->data[4] >> 3U));
  const uint16_t raw_accel_max = (uint16_t)((((uint16_t)pkt->data[6] & 0x1FU) << 4U) | ((uint16_t)pkt->data[5] >> 4U));

  out->set_speed_kph = 0.1f * (float)raw_set_speed;
  out->accel_min_mps2 = (0.04f * (float)raw_accel_min) - 15.0f;
  out->accel_max_mps2 = (0.04f * (float)raw_accel_max) - 15.0f;
  out->acc_state = (uint8_t)(pkt->data[1] >> 4U);
  out->aeb_event = (uint8_t)(pkt->data[2] & 0x03U);
  out->counter = (uint8_t)(pkt->data[6] >> 5U);
  return true;
}

static inline bool fsd_decode_das_status(const FsdCanPacket *pkt, FsdDasStatusMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_DAS_STATUS) || (pkt->len != 8U)) {
    return false;
  }
  out->autopilot_state = (uint8_t)(pkt->data[0] & 0x0FU);
  out->blindspot_left = (uint8_t)((pkt->data[0] >> 4U) & 0x03U);
  out->blindspot_right = (uint8_t)((pkt->data[0] >> 6U) & 0x03U);
  const uint8_t raw_limit = (uint8_t)(pkt->data[1] & 0x1FU);
  out->fused_speed_limit_kph = ((raw_limit == 0U) || (raw_limit >= 30U)) ? 0U : (uint8_t)(raw_limit * 5U);
  out->hands_on_state = (uint8_t)((pkt->data[5] >> 2U) & 0x0FU);
  out->auto_lane_change_state = (uint8_t)((((uint8_t)pkt->data[6] & 0x07U) << 2U) | (pkt->data[5] >> 6U));
  out->counter = (uint8_t)(pkt->data[6] >> 4U);
  return true;
}

static inline bool fsd_decode_di_speed(const FsdCanPacket *pkt, FsdDiSpeedMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_DI_SPEED) || (pkt->len != 8U)) {
    return false;
  }
  const uint16_t raw_speed = (uint16_t)(((uint16_t)pkt->data[2] << 4U) | ((uint16_t)pkt->data[1] >> 4U));
  const float speed_kph = ((float)raw_speed * 0.08f) - 40.0f;
  out->speed_mps = speed_kph * FSD_KPH_TO_MS;
  out->gas_pressed = ((pkt->data[4] >> 2U) & 0x01U) != 0U;
  out->counter = (uint8_t)(pkt->data[1] & 0x0FU);
  return true;
}

static inline bool fsd_decode_esp_b(const FsdCanPacket *pkt, FsdEspBMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_ESP_B) || (pkt->len != 8U)) {
    return false;
  }
  const uint16_t raw_speed = (uint16_t)((((uint16_t)pkt->data[6] & 0x0FU) << 6U) | ((uint16_t)pkt->data[5] >> 2U));
  out->speed_mps = ((float)raw_speed * 0.5f) * FSD_KPH_TO_MS;
  out->wheel_speeds_qf = (pkt->data[5] & 0x01U) != 0U;
  out->standstill = ((pkt->data[5] >> 1U) & 0x01U) != 0U;
  out->counter = (uint8_t)(pkt->data[6] >> 4U);
  return true;
}

static inline bool fsd_decode_esp_status(const FsdCanPacket *pkt, FsdEspStatusMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_ESP_STATUS) || (pkt->len != 8U)) {
    return false;
  }
  const uint8_t brake_apply = (uint8_t)((pkt->data[3] >> 5U) & 0x03U);
  out->driver_brake_apply = brake_apply;
  out->brake_pressed = (brake_apply == 2U);
  out->qf_valid = (brake_apply != 0U) && (brake_apply != 3U);
  out->counter = (uint8_t)(pkt->data[1] & 0x0FU);
  return true;
}

static inline bool fsd_decode_di_state(const FsdCanPacket *pkt, FsdDiStateMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_DI_STATE) || (pkt->len != 8U)) {
    return false;
  }
  const uint8_t cruise = (uint8_t)((pkt->data[1] >> 4U) & 0x07U);
  const uint8_t autopark = (uint8_t)((pkt->data[3] >> 1U) & 0x0FU);
  out->cruise_state = cruise;
  out->autopark_state = autopark;
  out->cruise_enabled = (cruise == 2U) || (cruise == 3U) || (cruise == 4U) || (cruise == 6U) || (cruise == 7U);
  out->summon_now = (autopark == 3U) || (autopark == 4U) || (autopark == 9U);
  out->digital_speed_half = (uint16_t)(((uint16_t)pkt->data[2] << 1U) | (pkt->data[1] >> 7U));
  out->speed_units_kph = (pkt->data[3] & 0x01U) != 0U;
  out->counter = (uint8_t)(pkt->data[1] & 0x0FU);
  return true;
}

static inline bool fsd_decode_di_system_status(const FsdCanPacket *pkt, FsdDiSystemStatusMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_DI_SYSTEM_STATUS) || (pkt->len != 8U)) {
    return false;
  }
  out->gear = (uint8_t)((pkt->data[2] >> 5U) & 0x07U);
  out->accel_pedal_pos_raw = pkt->data[4];
  out->accel_pedal_valid = (pkt->data[4] != 255U);
  out->accel_pedal_pos_pct = out->accel_pedal_valid ? (0.4f * (float)pkt->data[4]) : 0.0f;
  out->counter = (uint8_t)(pkt->data[1] & 0x0FU);
  return true;
}

static inline bool fsd_decode_ui_warning(const FsdCanPacket *pkt, FsdUiWarningMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_UI_WARNING) || (pkt->len != 7U)) {
    return false;
  }
  const uint8_t lb = (uint8_t)(pkt->data[3] & 0x03U);
  const uint8_t rb = (uint8_t)((pkt->data[3] >> 2U) & 0x03U);
  out->left_blinker = (lb == 1U) || (lb == 2U);
  out->right_blinker = (rb == 1U) || (rb == 2U);
  out->door_open = ((pkt->data[3] >> 4U) & 0x01U) != 0U;
  out->seatbelt_unlatched = ((pkt->data[1] >> 5U) & 0x01U) == 0U;
  out->counter = (uint8_t)(pkt->data[1] & 0x0FU);
  return true;
}

static inline bool fsd_decode_lv_power_state(const FsdCanPacket *pkt, FsdLvPowerStateMsg *out) {
  if ((pkt->addr != FSD_CAN_ID_LV_POWER_STATE) || (pkt->len != 8U)) {
    return false;
  }
  out->power_state = (uint8_t)((pkt->data[0] >> 5U) & 0x03U);
  out->drive_active = (out->power_state == 3U);
  out->counter = (uint8_t)(pkt->data[6] >> 4U);
  return true;
}
