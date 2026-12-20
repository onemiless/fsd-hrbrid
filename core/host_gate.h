#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "core/tesla_can.h"

/*
 * Host Isolation Gate for C3 Snapdragon 845 <-> Internal Panda.
 *
 * The 845 runs as an independent Linux computer for CAN monitoring, plotting,
 * and dashcam recording. It must NEVER interfere with Panda real-time CAN
 * forwarding or issue steering commands. Runtime mode requests are handled by the MCU.
 */
typedef enum {
  FSD_HOST_CMD_READ_TELEMETRY = 0U,
  FSD_HOST_CMD_READ_HEALTH = 1U,
  FSD_HOST_CMD_READ_FAULTS = 2U,
  FSD_HOST_CMD_READ_CAN_MIRROR = 3U,
  FSD_HOST_CMD_SET_FAN_PWM = 4U,
  FSD_HOST_CMD_SET_RUNTIME_MODES = 5U,

  /* Full config requires parked evidence. Reset and DFU require no coop intervention. */
  FSD_HOST_CMD_SET_CONFIG_FLASH = 10U,
  FSD_HOST_CMD_MCU_RESET = 11U,
  FSD_HOST_CMD_ENTER_DFU = 12U,

  /* Permanently blocked in Route 1 (845 has zero vehicle actuation authority) */
  FSD_HOST_CMD_WRITE_CAN_TX = 20U,
  FSD_HOST_CMD_SET_SAFETY_MODE = 21U
} FsdHostCmd;

typedef enum {
  FSD_HOST_OK = 0U,
  FSD_HOST_ERR_LOCKED_DRIVING = 1U,
  FSD_HOST_ERR_DISABLED_IN_ROUTE1 = 2U,
  FSD_HOST_ERR_UNKNOWN_CMD = 3U
} FsdHostGateResult;

/* Full config requires positively validated, fresh CAN evidence. */
typedef struct {
  bool lv_power_fresh;   /* Checksum+counter validated 0x221 received recently */
  bool ignition_drive;
  bool esp_b_fresh;      /* Validated 0x155 received recently */
  bool standstill;
  bool gear_fresh;
  uint8_t gear;
  bool fsd_active;
  bool cruise_enabled;
  bool coop_intervening;
} FsdHostGateContext;

typedef struct {
  uint32_t rejected_cnt;
  uint8_t last_rejected_cmd;
  uint8_t last_error;
} FsdHostGateStats;

static inline bool fsd_host_maintenance_unlocked(const FsdHostGateContext *ctx) {
  if (ctx == NULL) {
    return false;
  }
  /* Missing or stale evidence evaluates as LOCKED */
  if (ctx->lv_power_fresh && !ctx->ignition_drive && ctx->esp_b_fresh && ctx->standstill) {
    return true;
  }
  return ctx->gear_fresh && (ctx->gear == FSD_GEAR_P) && ctx->esp_b_fresh && ctx->standstill &&
         !ctx->fsd_active && !ctx->cruise_enabled;
}

static inline FsdHostGateResult fsd_host_check_cmd(FsdHostCmd cmd, const FsdHostGateContext *ctx,
                                                   FsdHostGateStats *stats) {
  FsdHostGateResult res = FSD_HOST_ERR_UNKNOWN_CMD;

  switch (cmd) {
    case FSD_HOST_CMD_READ_TELEMETRY:
    case FSD_HOST_CMD_READ_HEALTH:
    case FSD_HOST_CMD_READ_FAULTS:
    case FSD_HOST_CMD_READ_CAN_MIRROR:
    case FSD_HOST_CMD_SET_FAN_PWM:
    case FSD_HOST_CMD_SET_RUNTIME_MODES:
      res = FSD_HOST_OK;
      break;

    case FSD_HOST_CMD_SET_CONFIG_FLASH:
      res = fsd_host_maintenance_unlocked(ctx) ? FSD_HOST_OK : FSD_HOST_ERR_LOCKED_DRIVING;
      break;

    case FSD_HOST_CMD_MCU_RESET:
    case FSD_HOST_CMD_ENTER_DFU:
      res = ((ctx != NULL) && !ctx->coop_intervening) ? FSD_HOST_OK : FSD_HOST_ERR_LOCKED_DRIVING;
      break;

    case FSD_HOST_CMD_WRITE_CAN_TX:
    case FSD_HOST_CMD_SET_SAFETY_MODE:
      res = FSD_HOST_ERR_DISABLED_IN_ROUTE1;
      break;

    default:
      res = FSD_HOST_ERR_UNKNOWN_CMD;
      break;
  }

  if ((res != FSD_HOST_OK) && (stats != NULL)) {
    stats->rejected_cnt++;
    stats->last_rejected_cmd = (uint8_t)cmd;
    stats->last_error = (uint8_t)res;
  }
  return res;
}
