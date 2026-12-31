#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "core/hybrid_fsm.h"
#include "firmware/app/can_wire.h"
#include "firmware/app/ambient.h"
#include "firmware/app/speed_wheel.h"

/*
 * Pure, host-testable firmware integration layer around FsdHybridContext.
 *
 * Runs only from ISRs that share one NVIC priority (CAN RX/TX, USB, SPI, 10 Hz tick), so
 * calls never nest and need no locking. All hardware access goes through FsdFwHal; every
 * callback is required (non-NULL). The 845 can read state, set fan power, select runtime
 * modes, upload config while parked and request reset / DFU outside coop intervention.
 * Host silence has no effect on the FSM. The host cannot command CAN TX or the relay.
 *
 * Relay readback: Panda hardware has no relay-contact feedback pin. hal.relay_driven() (and
 * FsdFwStatusV1.relay_driven) only reflects the harness driver's commanded coil state. A
 * welded or stuck relay is detected electrically by observing the OEM 0x488 on the party bus
 * (Bus 0) after the split settles (FSD_FW_RELAY_SETTLE_US), which latches RELAY_MALFUNCTION.
 */

/*
 * M2a builds are strictly pass-through: 0xA5 commits of any config with enabled != 0 are
 * rejected (DISABLED_IN_ROUTE1). Only an M3 build (-DFSD_ALLOW_M3_COOP=1) can arm coop steering.
 */
#ifndef FSD_ALLOW_M3_COOP
#define FSD_ALLOW_M3_COOP 0
#endif

#ifndef FSD_PASSIVE_LISTEN_ONLY
#define FSD_PASSIVE_LISTEN_ONLY 0
#endif

/*
 * Boot-time coop default (M3 builds only): 1 boots with cfg.enabled = 1. The host can still toggle
 * it at runtime through 0xA6; config changes stay RAM-only.
 */
#ifndef FSD_DEFAULT_COOP_ENABLED
#define FSD_DEFAULT_COOP_ENABLED 0
#endif

#if (FSD_DEFAULT_COOP_ENABLED != 0) && ((FSD_ALLOW_M3_COOP == 0) || (FSD_PASSIVE_LISTEN_ONLY != 0))
#error "FSD_DEFAULT_COOP_ENABLED requires FSD_ALLOW_M3_COOP=1 and FSD_PASSIVE_LISTEN_ONLY=0"
#endif

#if defined(FSD_BLACK_PANDA) && FSD_DEFAULT_COOP_ENABLED
#define FSD_BLACK_SETTINGS 1
#include "firmware/app/settings_store.h"
#endif

#ifdef FSD_BLACK_PANDA
#if FSD_PASSIVE_LISTEN_ONLY
#define FSD_FW_VERSION_STR "fsd-hybrid-black-listen"
#elif FSD_ALLOW_M3_COOP
#define FSD_FW_VERSION_STR "fsd-hybrid-black-m3.4.13-rate1"
#else
#define FSD_FW_VERSION_STR "fsd-hybrid-black-m2a"
#endif
#elif FSD_PASSIVE_LISTEN_ONLY
#define FSD_FW_VERSION_STR "fsd-hybrid-m2a-listen"
#elif FSD_ALLOW_M3_COOP
#define FSD_FW_VERSION_STR "fsd-hybrid-m3.3.4"
#else
#define FSD_FW_VERSION_STR "fsd-hybrid-m2a"
#endif
#define FSD_FW_STATUS_MAGIC 0x4657U /* "FW" */
#define FSD_FW_STATUS_VERSION 1U
#define FSD_FW_CTRL_MAX_RESP 64U    /* Panda EP0 USBPACKET_MAX_SIZE */
#define FSD_FW_BUS_CNT 3U
#define FSD_FW_HW_TYPE_BLACK 3U
#define FSD_FW_HW_TYPE_DOS 6U
#define FSD_FW_HW_TYPE_TRES 9U
#define FSD_FW_HARNESS_NC 0U        /* HARNESS_STATUS_NC */
#define FSD_FW_UID_LEN 12U
#define FSD_FW_FAN_MAX_PCT 100U
#define FSD_FW_TICKS_PER_S 10U
/* OEM 0x488 seen on the party bus this long after the relay split means the relay did not open */
#define FSD_FW_RELAY_SETTLE_US 100000U

/* Control requests (USB EP0 setup / SPI endpoint 0) */
#define FSD_REQ_TELEM_READ      0xA0U
#define FSD_REQ_STEER_EVT_READ  0xA1U
#define FSD_REQ_STATUS_READ     0xA2U
#define FSD_REQ_CONFIG_READ     0xA3U
#define FSD_REQ_CONFIG_STAGE    0xA4U
#define FSD_REQ_CONFIG_COMMIT   0xA5U
#define FSD_REQ_SET_RUNTIME_MODES 0xA6U
#define FSD_REQ_SET_ARM_POLICY  0xA7U
#define FSD_REQ_ASSIST_READ     0xA9U
#define FSD_REQ_ASSIST_STAGE    0xAAU
#define FSD_REQ_ASSIST_COMMIT   0xABU
#define FSD_REQ_GET_MICROS      0xA8U
#define FSD_REQ_SET_FAN_POWER   0xB1U
#define FSD_REQ_GET_FAN_RPM     0xB2U
#define FSD_REQ_MIRROR_RESET    0xC0U
#define FSD_REQ_GET_HW_TYPE     0xC1U
#define FSD_REQ_CAN_HEALTH      0xC2U
#define FSD_REQ_GET_UID         0xC3U
#define FSD_REQ_ENTER_DFU       0xD1U
#define FSD_REQ_GET_VERSION     0xD6U
#define FSD_REQ_MCU_RESET       0xD8U
#define FSD_REQ_CLEAR_QUEUE     0xF1U
#define FSD_REQ_HOST_PING       0xF3U
/* Panda requests that are permanently rejected */
#define FSD_REQ_DEBUG_RELAY     0xC5U
#define FSD_REQ_OBD_MUX         0xDBU
#define FSD_REQ_SET_SAFETY_MODE 0xDCU
#define FSD_REQ_SET_BITRATE     0xDEU
#define FSD_REQ_ALT_EXPERIENCE  0xDFU
#define FSD_REQ_LOOPBACK        0xE5U
#define FSD_REQ_POWER_SAVE      0xE7U
#define FSD_REQ_TX_WHITELIST_A  0xE9U
#define FSD_REQ_TX_WHITELIST_B  0xEAU
#define FSD_REQ_DISABLE_HB      0xF8U

#define FSD_FW_CLEAR_RX_MIRROR 0xFFFFU
#define FSD_FW_DFU_ROM_BOOTLOADER 0U /* ST system-memory DFU */
#define FSD_FW_DFU_SOFTLOADER 1U     /* Panda bootstub softloader */
#define FSD_FW_TELEM_CHUNK 64U
#define FSD_FW_CONFIG_CHUNK 64U

/* Host transports: each keeps its own chunked staging (Tres serves USB and SPI concurrently) */
#define FSD_FW_TRANSPORT_USB 0U
#define FSD_FW_TRANSPORT_SPI 1U
#define FSD_FW_TRANSPORT_CNT 2U

/* FsdFwStatusV1.flags */
#define FSD_FW_FLAG_RELAY_ENGAGED     (1U << 0)
#define FSD_FW_FLAG_HARNESS_READY     (1U << 1)
#define FSD_FW_FLAG_IGNITION_DRIVE    (1U << 2)
#define FSD_FW_FLAG_COOP_ENABLED      (1U << 3)
#define FSD_FW_FLAG_MAINT_UNLOCKED    (1U << 4)
#define FSD_FW_FLAG_HOST_PING         (1U << 5)
#define FSD_FW_FLAG_TELEM_STAGED      (1U << 6)
#define FSD_FW_FLAG_RELAY_MALFUNCTION (1U << 7) /* Detected at least once since boot */
#define FSD_FW_FLAG_NAG_KILL          (1U << 8) /* cfg.nag_mode == FSD_NAG_MODE_KILL */
#define FSD_FW_FLAG_NAG_SL            (1U << 9) /* cfg.nag_mode == FSD_NAG_MODE_SL */
#define FSD_FW_FLAG_ARM_WHILE_AP      (1U << 10) /* cfg.arm_while_ap_active == 1 (test option) */

#define FSD_FW_STATIC_ASSERT(cond, name) typedef char fsd_fw_assert_##name[(cond) ? 1 : -1]

typedef struct {
  void (*set_relay)(bool intercept);               /* Drive harness intercept relay */
  bool (*relay_driven)(void);                      /* Commanded coil state only (no contact feedback) */
  bool (*can_tx)(const CANPacket_t *pkt, uint8_t bus); /* Internal forward TX; false on queue full */
  bool (*vehicle_bus)(bool enable);
  bool (*vehicle_ready)(void);
  bool (*vehicle_tx_busy)(void);
  bool (*cancel_vehicle)(void);
  void (*can_abort_tx)(void);                      /* Drop every queued + in-mailbox forward TX */
  bool (*can_mirror)(const CANPacket_t *pkt);      /* Host RX mirror; false on queue full */
  void (*mirror_reset_asm)(uint8_t transport);     /* Reset one transport's mirror reassembly only */
  void (*mirror_clear)(void);                      /* Drop all queued mirror frames */
  void (*set_fan_pwm)(uint8_t pct);
  uint16_t (*read_fan_rpm)(void);
  uint32_t (*read_can_health)(uint8_t bus, uint8_t *out, uint32_t max_len);
  void (*read_uid)(uint8_t *out);                  /* FSD_FW_UID_LEN bytes */
  void (*bootkick)(bool ignition, bool recent_host_ping); /* 1 Hz SOM power sequencing */
  void (*enter_dfu)(uint8_t mode);                 /* FSD_FW_DFU_* (Panda 0xD1 param1 semantics) */
  void (*mcu_reset)(void);
} FsdFwHal;

/* Fixed 64-byte little-endian status record (control request 0xA2) */
typedef struct {
  uint16_t magic;
  uint8_t version;
  uint8_t hw_type;
  uint8_t state;                  /* FsdHybridState */
  uint8_t steer_proto;            /* FsdSteerProtocol */
  uint8_t harness_status;         /* 0 = NC, 1 = normal, 2 = flipped */
  uint8_t relay_driven;           /* Commanded relay coil state (no contact feedback exists) */
  uint32_t fault_mask;            /* FsdFaultBits */
  uint16_t flags;                 /* FSD_FW_FLAG_* */
  uint16_t voltage_mv;
  uint32_t uptime_s;
  uint32_t rx_overflow_cnt;       /* Host mirror queue drops */
  uint32_t tx_overflow_cnt;       /* Internal forward TX queue drops */
  uint16_t telem_overflow_cnt;    /* Low 16 bits (wrapping) */
  uint16_t steer_evt_overflow_cnt;/* Low 16 bits (wrapping) */
  uint16_t host_rejected_cnt;     /* Low 16 bits (wrapping) */
  uint16_t can_init_diag;
  uint32_t can_rx_cnt[FSD_FW_BUS_CNT];
  uint32_t can_fwd_cnt[FSD_FW_BUS_CNT]; /* Indexed by source bus */
  uint32_t crc32;                 /* IEEE CRC32 over all preceding bytes */
} FsdFwStatusV1;

FSD_FW_STATIC_ASSERT(sizeof(FsdFwStatusV1) == 64U, status_is_64_bytes);
FSD_FW_STATIC_ASSERT(sizeof(FsdTelemetryV1) == 92U, telemetry_is_92_bytes);
FSD_FW_STATIC_ASSERT(sizeof(FsdSteerEventV1) == 36U, steer_event_is_36_bytes);
FSD_FW_STATIC_ASSERT((sizeof(FsdHybridConfig) % 2U) == 0U, config_is_word_aligned);
FSD_FW_STATIC_ASSERT(sizeof(FsdHybridConfig) == 96U, config_is_96_bytes);

typedef struct {
  FsdHybridContext ctx;
  FsdFwHal hal;
  uint8_t hw_type;
  uint8_t harness_status;
  uint16_t voltage_mv;

  bool relay_engaged;             /* Last commanded hardware relay state */
  uint32_t relay_engaged_ts_us;
  bool relay_settled;             /* Latched once FSD_FW_RELAY_SETTLE_US elapsed: immune to u32 wrap */
  uint32_t relay_isr_drop_cnt;    /* Relay released inside CAN RX (fault), not at the tick */
  uint32_t relay_malfunction_cnt;

  uint16_t can_init_diag;          /* Last completed retry mask + sticky restart causes */
  bool can_ready;                 /* Required CAN controllers (CAN0 + CAN2) initialized */
  bool allow_m3_coop;             /* FSD_ALLOW_M3_COOP at build time; fixed after init */
  bool recent_host_ping;          /* 0xF3 seen this second; only feeds bootkick */
  uint8_t tick_div;
  uint32_t uptime_s;

  uint32_t rx_overflow_cnt;
  uint32_t tx_overflow_cnt;
  uint32_t tx_aborted_cnt;        /* Relay drops that canceled queued / in-mailbox TX */
  uint32_t can_rx_cnt[FSD_FW_BUS_CNT];
  uint32_t can_fwd_cnt[FSD_FW_BUS_CNT];
  uint32_t can_tx_done_cnt[FSD_FW_BUS_CNT]; /* Hardware TX wire completions (bxCAN TXOK / FDCAN TFE) */
  uint32_t rx_rtr_cnt;            /* Remote frames: forwarded opaque, never decoded */
  uint32_t rx_bad_dlc_cnt;        /* Classic frames with DLC > 8: dropped */
  uint32_t x488_tx_inflight_cnt;  /* Count of queued Bus 2->0 0x488 frames awaiting HW TX completion */
  FsdCanPacket x488_last_queued;
  int32_t x488_last_orig_01deg;
  uint8_t x488_last_ctrl_type;

  uint8_t pending_maint_req;      /* 0xD1 / 0xD8 accepted, executed by the next tick if still unlocked */
  uint8_t pending_dfu_mode;
  uint32_t maint_cancel_cnt;      /* Deferred DFU / reset cancelled by coop intervention */

  FsdTelemetryV1 telem_stage[FSD_FW_TRANSPORT_CNT];
  bool telem_staged[FSD_FW_TRANSPORT_CNT];
  FsdHybridConfig cfg_stage;
  FsdAmbient ambient;
  FsdLampStyle lamp_style, staged_lamp[FSD_FW_TRANSPORT_CNT];
  FsdSpeedWheel wheel;
  bool vehicle_active, vehicle_failed, vehicle_seen;
  uint32_t vehicle_seen_us;
  uint8_t vehicle_pending_ticks;
  uint8_t assist_flags;
#ifdef FSD_BLACK_PANDA
#ifdef FSD_BLACK_SETTINGS
  FsdSettingsStore *store;
  bool settings_error;
#endif
  uint8_t touch_peak;
  uint32_t touch_us;
#endif
  int8_t offsets[29]; /* limit = (index + 1) * 5, INT8_MAX means unconfigured */
  int8_t staged_offsets[FSD_FW_TRANSPORT_CNT][29];
  bool staging[FSD_FW_TRANSPORT_CNT];
} FsdFw;

static inline void fsd_fw_put_u16(uint8_t *dst, uint16_t v) {
  dst[0] = (uint8_t)(v & 0xFFU);
  dst[1] = (uint8_t)(v >> 8U);
}

static inline void fsd_fw_put_u32(uint8_t *dst, uint32_t v) {
  dst[0] = (uint8_t)(v & 0xFFU);
  dst[1] = (uint8_t)((v >> 8U) & 0xFFU);
  dst[2] = (uint8_t)((v >> 16U) & 0xFFU);
  dst[3] = (uint8_t)(v >> 24U);
}

#ifdef FSD_BLACK_SETTINGS
static inline void fsd_black_defaults(FsdFw *fw, FsdHybridConfig *cfg) {
  cfg->enabled = 1U;
  cfg->disengage_torque_nm = 5.0f;
  cfg->nag_mode = FSD_NAG_MODE_SL;
  fw->assist_flags = 3U;
  fw->lamp_style = (FsdLampStyle){40U, 10U, {255U, 0U, 0U}};
  memset(fw->offsets, 0, sizeof(fw->offsets));
  fw->offsets[30 / 5 - 1] = 20;
  fw->offsets[40 / 5 - 1] = 20;
  fw->offsets[50 / 5 - 1] = 20;
  fw->offsets[60 / 5 - 1] = 20;
  fw->offsets[70 / 5 - 1] = 15;
  fw->offsets[90 / 5 - 1] = 10;
}

#include "firmware/app/black_settings.h"
#endif
FSD_FW_STATIC_ASSERT(sizeof(FsdLampStyle) == 5U, lamp_wire_size);
static inline void fsd_fw_init(FsdFw *fw, const FsdFwHal *hal, uint8_t hw_type) {
  memset(fw, 0, sizeof(*fw));
  fw->lamp_style = (FsdLampStyle){100U, 30U, {255U, 0U, 0U}};
  memset(fw->offsets, INT8_MAX, sizeof(fw->offsets));
  fw->hal = *hal;
  fw->hw_type = hw_type;
  fw->allow_m3_coop = (FSD_ALLOW_M3_COOP != 0);
  FsdHybridConfig cfg = (FSD_DEFAULT_COOP_ENABLED != 0) ? fsd_config_default_m3() : fsd_config_default_passthrough();
#ifdef FSD_BLACK_PANDA
  cfg.disengage_torque_nm = 5.0f;
#if FSD_DEFAULT_COOP_ENABLED
  fsd_black_defaults(fw, &cfg);
#endif
  fsd_config_seal(&cfg);
#endif
  fsd_hybrid_init(&fw->ctx, &cfg);
  fw->cfg_stage = fw->ctx.cfg;
}

static inline void fsd_fw_relay_malfunction(FsdFw *fw) {
  fw->relay_malfunction_cnt++;
  fsd_hybrid_enter_fault(&fw->ctx, FSD_FAULT_RELAY_MALFUNCTION);
}

static inline void fsd_fw_stop_vehicle(FsdFw *fw) {
  if (fw->vehicle_active || fw->vehicle_pending_ticks || fw->vehicle_failed) {
    fw->vehicle_pending_ticks = 0U;
    fw->vehicle_active = false;
    fw->vehicle_failed |= !fw->hal.vehicle_bus(false);
  }
  fw->vehicle_seen = false;
  fw->ambient = (FsdAmbient){0};
  fw->wheel = (FsdSpeedWheel){0};
}

static inline void fsd_fw_vehicle_tx(FsdFw *fw, const FsdCanPacket *msg) {
  CANPacket_t tx = {0};
  tx.bus = FSD_BUS_VEHICLE;
  tx.addr = msg->addr;
  tx.data_len_code = msg->len;
  memcpy(tx.data, msg->data, msg->len);
  can_wire_set_checksum(&tx);
  if (!fw->hal.can_tx(&tx, FSD_BUS_VEHICLE)) {
    if (msg->addr == 0x3C2U) {
      fw->wheel.blocked = true;
    }
  }
}

static inline uint8_t fsd_fw_speed_target(const FsdFw *fw) {
  const uint8_t limit = fw->ctx.last_das_status.fused_speed_limit_kph;
  if ((limit == 0U) || (limit > 145U) || ((limit % 5U) != 0U)) {
    return 0U;
  }
  const int8_t offset = fw->offsets[(limit / 5U) - 1U];
  return (offset == INT8_MAX) ? 0U : (uint8_t)(limit + offset);
}

/* Physical bypass: close the relay and cancel every forward still queued or in a TX mailbox */
static inline void fsd_fw_drop_relay(FsdFw *fw) {
  fw->relay_engaged = false;
  fw->relay_settled = false;
  fw->hal.set_relay(false);
  fw->hal.can_abort_tx();
  fsd_fw_stop_vehicle(fw);
  fw->tx_aborted_cnt++;
  if (fw->x488_tx_inflight_cnt > 0U) {
    /* Queued 0x488 frame(s) may have been canceled before reaching the wire: clear TX ref + record abort */
    fw->x488_tx_inflight_cnt = 0U;
    fw->ctx.last_tx_angle_valid = false;
    fsd_hybrid_emit_steer_event(&fw->ctx, &fw->x488_last_queued, fw->x488_last_orig_01deg, FSD_BUS_DROP,
                                false, fw->x488_last_ctrl_type, FSD_GUARD_FWD_TX_ABORTED);
  }
}

static inline void fsd_fw_forward_failed(FsdFw *fw) {
  // A completion interrupt may also follow a deliberate abort during relay release.
  if (fw->relay_engaged) {
    fw->ctx.last_tx_angle_valid = false;
    fsd_hybrid_enter_fault(&fw->ctx, FSD_FAULT_FWD_TX_FAILURE);
    fw->relay_isr_drop_cnt++;
    fsd_fw_drop_relay(fw);
  }
}

/*
 * Hardware TX completion hook: distinguishes confirmed wire TX from software enqueue.
 * - bxCAN passes the exact completed mailbox (addr, extended) with bus_drained=false:
 *   unrelated PARTY frames never clear an in-flight 0x488.
 * - FDCAN passes bus_drained=true only when BOTH hardware TXBRP == 0 and the software
 *   TX queue for `bus` are completely empty (zero queued or pending frames remain).
 */
static inline void fsd_fw_on_can_tx_done(FsdFw *fw, uint8_t bus, uint32_t addr, bool extended, bool bus_drained) {
  if (bus < FSD_FW_BUS_CNT) {
    fw->can_tx_done_cnt[bus]++;
  }
  if (bus == FSD_BUS_PARTY) {
    if (bus_drained) {
      fw->x488_tx_inflight_cnt = 0U;
    } else if (!extended && (addr == FSD_CAN_ID_DAS_STEERING_CTRL) && (fw->x488_tx_inflight_cnt > 0U)) {
      fw->x488_tx_inflight_cnt--;
    }
  }
}

/* Release the hardware relay the moment the FSM stops wanting it (never engages here) */
static inline void fsd_fw_release_relay_if_unwanted(FsdFw *fw) {
  if (fw->relay_engaged && !fsd_hybrid_want_relay_intercept(&fw->ctx)) {
    fw->relay_isr_drop_cnt++;
    fsd_fw_drop_relay(fw);
  }
}

/* Settle window is latched, so > 71.58 min of continuous split never reopens it on u32 wrap */
static inline bool fsd_fw_relay_settled(FsdFw *fw, uint32_t now_us) {
  if (fw->relay_engaged && !fw->relay_settled &&
      (fsd_elapsed_us(now_us, fw->relay_engaged_ts_us) >= FSD_FW_RELAY_SETTLE_US)) {
    fw->relay_settled = true;
  }
  return fw->relay_settled;
}

static inline void fsd_fw_mirror(FsdFw *fw, const CANPacket_t *pkt) {
  if (!fw->hal.can_mirror(pkt)) {
    fw->rx_overflow_cnt++;
  }
}

/* A short intervention may start and finish between supervisor ticks. Cancel on
 * entry as well as at the tick, so a later exit cannot revive an accepted request. */
static inline void fsd_fw_recheck_maintenance(FsdFw *fw, uint32_t now_us) {
  if (fw->pending_maint_req != 0U) {
    const FsdHostCmd cmd = (fw->pending_maint_req == FSD_REQ_ENTER_DFU) ? FSD_HOST_CMD_ENTER_DFU : FSD_HOST_CMD_MCU_RESET;
    if (fsd_hybrid_check_host_cmd(&fw->ctx, cmd, now_us) != FSD_HOST_OK) {
      fw->pending_maint_req = 0U;
      fw->maint_cancel_cnt++;
    }
  }
}

#ifdef FSD_BLACK_PANDA
static inline void fsd_fw_touch(FsdFw *fw, uint8_t points, uint32_t now_us) {
  // UI_status2 is nominally 2 Hz. Discard a gesture interrupted by missing samples.
  if (fsd_elapsed_us(now_us, fw->touch_us) > 1200000U) {
    fw->touch_peak = 0U;
  }
  fw->touch_us = now_us;
  if (points != 0U) {
    if (points > fw->touch_peak) { fw->touch_peak = points; }
    return;
  }

  const uint8_t peak = fw->touch_peak;
  fw->touch_peak = 0U;
  uint8_t flags = fw->assist_flags;
  const FsdHybridConfig *cfg = &fw->ctx.cfg;
  if (peak == 3U) {
    fsd_hybrid_set_runtime_modes(&fw->ctx, !cfg->enabled, -1, now_us);
  } else if (peak == 4U) {
    flags ^= 2U;
  } else if (peak == 5U) {
    const bool on = !cfg->enabled && !flags && (cfg->nag_mode == FSD_NAG_MODE_OFF);
    fsd_hybrid_set_runtime_modes(&fw->ctx, on, on ? FSD_NAG_MODE_SL : FSD_NAG_MODE_OFF, now_us);
    flags = on ? 3U : 0U;
  } else {
    return;
  }
  if (peak != 4U) { fw->cfg_stage = *cfg; }
  if (flags != fw->assist_flags) {
    if (fw->vehicle_active && !fw->hal.cancel_vehicle()) { fw->vehicle_failed = true; }
    if (!(flags & 1U)) { fw->ambient = (FsdAmbient){0}; }
    if (!(flags & 2U)) {
      fw->wheel.target = 0U;
      fw->wheel.idle.len = 0U;
      if (fw->wheel.pending) { fw->wheel.blocked = true; }
    }
    fw->assist_flags = flags;
  }
}
#endif

/*
 * CAN RX ISR hook (Modify-on-Forward). Classic data frames run through the core FSM; CAN-FD
 * and remote (RTR) frames are never interpreted and route untouched 0 <-> 2 while the relay
 * is split (BRS / RTR travel in tx.meta). Classic frames with DLC > 8 are dropped. Forwarding
 * only happens while the hardware relay is actually engaged, so a closed relay never sees
 * duplicated frames. A forward that cannot be enqueued latches FWD_TX_FAILURE and drops to
 * physical bypass at once: no receipt, and core/ keeps no TX reference for the unsent frame.
 */
static inline void fsd_fw_on_can_rx(FsdFw *fw, const CANPacket_t *rx, uint32_t now_us) {
  const uint8_t bus = (uint8_t)rx->bus;
  if (bus < FSD_FW_BUS_CNT) {
    fw->can_rx_cnt[bus]++;
  }
  if ((rx->fd == 0U) && (rx->data_len_code > CAN_CLASSIC_MAX_DLC)) {
    fw->rx_bad_dlc_cnt++;
    return;
  }
  const uint8_t len = GET_LEN(rx);
  const bool rtr = (rx->meta & CAN_META_RTR) != 0U;
  fw->rx_rtr_cnt += rtr ? 1U : 0U;

  CANPacket_t tx;
  bool modified = false;
  const bool classic_data = (rx->fd == 0U) && !rtr;
  int dest = FSD_BUS_DROP;
  bool is_x488 = false;
  FsdCanPacket pkt = {0};
  int32_t x488_orig_01deg = 0;

  if (classic_data) {
    pkt.addr = (uint16_t)(rx->addr & 0xFFFFU); /* core ignores extended frames */
    pkt.bus = bus;
    pkt.len = len;
    pkt.extended = (uint8_t)rx->extended;
    pkt.ts_us = now_us;
    memcpy(pkt.data, rx->data, len);
    is_x488 = (rx->extended == 0U) && (bus == FSD_BUS_AP_PARTY) &&
              (rx->addr == FSD_CAN_ID_DAS_STEERING_CTRL) && (len == 4U);
    if (is_x488) {
      x488_orig_01deg = fsd_steering_phys_01deg(&pkt);
    }

    /* Split relay: the OEM 0x488 must only ever appear on the AP side (our own TX is not received) */
    if (fw->relay_engaged && (rx->extended == 0U) && (bus == FSD_BUS_PARTY) &&
        (rx->addr == FSD_CAN_ID_DAS_STEERING_CTRL) && fsd_fw_relay_settled(fw, now_us)) {
      fsd_fw_relay_malfunction(fw);
    }

    dest = fsd_hybrid_process_rx_and_fwd(&fw->ctx, &pkt);
    if ((bus == FSD_BUS_VEHICLE) && !pkt.extended && !rx->returned && !rx->rejected) {
      if (fw->can_ready && fw->harness_status != FSD_FW_HARNESS_NC) {
        fw->vehicle_seen = true;
        fw->vehicle_seen_us = now_us;
#ifdef FSD_BLACK_PANDA
        if (fw->allow_m3_coop && !FSD_PASSIVE_LISTEN_ONLY && (pkt.addr == 0x3DFU) && (len == 8U)) {
          fsd_fw_touch(fw, pkt.data[3], now_us);
        }
#endif
      }
      if (fw->vehicle_active && !fw->vehicle_failed && fw->ctx.ignition_drive) {
        if ((fw->assist_flags & 1U) && fw->relay_settled && fw->ctx.intercept_settled) {
          fsd_ambient_rx(&fw->ambient, &pkt);
        }
        FsdCanPacket wheel;
        if ((fw->assist_flags & 2U) && (len == 8U) &&
            (fw->relay_settled || fw->ctx.state == HYBRID_STATE_ARMING_WAIT) &&
            fsd_speed_wheel(&fw->wheel, &fw->ctx, &pkt, fsd_fw_speed_target(fw), fw->hal.vehicle_tx_busy(), &wheel)) {
          fsd_fw_vehicle_tx(fw, &wheel);
        }
      }
    }
    if (is_x488 && (fw->ctx.state == HYBRID_STATE_COOP_ACTIVE)) {
      fsd_fw_recheck_maintenance(fw, now_us);
    }
  } else if (fsd_hybrid_want_relay_intercept(&fw->ctx)) {
    dest = (bus == FSD_BUS_PARTY)    ? (int)FSD_BUS_AP_PARTY
         : (bus == FSD_BUS_AP_PARTY) ? (int)FSD_BUS_PARTY
                                     : FSD_BUS_DROP;
  } else {
    dest = FSD_BUS_DROP;
  }

  /* Instant hardware drop on EPAS/OEM AP fault, speed mismatch, limiter violation, relay malfunction */
  fsd_fw_release_relay_if_unwanted(fw);

  if ((dest >= 0) && fw->relay_engaged) {
    tx = *rx;
    modified = classic_data && (memcmp(pkt.data, rx->data, len) != 0);
    if (modified) {
      memcpy(tx.data, pkt.data, len);
    }
    tx.bus = (unsigned int)dest;
    tx.returned = 0U;
    tx.rejected = 0U;
    can_wire_set_checksum(&tx);
    const bool queued = fw->hal.can_tx(&tx, (uint8_t)dest);
    // process_can may synchronously report failure of the preceding mailbox.
    if (queued && fw->relay_engaged) {
      if (bus < FSD_FW_BUS_CNT) {
        fw->can_fwd_cnt[bus]++;
      }
      if (is_x488 && ((uint8_t)dest == FSD_BUS_PARTY)) {
        fw->x488_tx_inflight_cnt++;
        fw->x488_last_queued = pkt;
        fw->x488_last_orig_01deg = x488_orig_01deg;
        fw->x488_last_ctrl_type = fw->ctx.last_steer_ctrl.logical_ctrl_type;
      }
    } else {
      if (!queued) { fw->tx_overflow_cnt++; }
      fsd_fw_forward_failed(fw);
      if (is_x488) {
        /* Emit explicit drop record so offline logs never mistake the pre-enqueue event for delivery */
        fsd_hybrid_emit_steer_event(&fw->ctx, &pkt, x488_orig_01deg, FSD_BUS_DROP, false,
                                    fw->ctx.last_steer_ctrl.logical_ctrl_type, FSD_GUARD_FWD_TX_FAILED);
      }
      dest = FSD_BUS_DROP;
    }
  } else {
    dest = FSD_BUS_DROP;
  }

  fsd_fw_mirror(fw, rx);
  /* Queued-for-TX mirror for modified frames (hardware wire completion tracked in can_tx_done_cnt) */
  if ((dest >= 0) && modified) {
    tx.returned = 1U;
    can_wire_set_checksum(&tx);
    fsd_fw_mirror(fw, &tx);
  }
}

/*
 * 10 Hz supervisor tick. Zero host coupling: nothing here depends on 845 traffic except
 * the bootkick "recent ping" input, which only sequences SOM power.
 */
static inline void fsd_fw_tick_10hz(FsdFw *fw, uint32_t now_us, uint8_t harness_status, bool can_ready,
                                    bool ignition_line, uint16_t voltage_mv) {
  /* Check before the supervisor can transition from an intervention to bypass. */
  fsd_fw_recheck_maintenance(fw, now_us);
  fw->harness_status = harness_status;
  fw->can_ready = can_ready;
  fw->voltage_mv = voltage_mv;
  /* No interception unless the harness is present AND the required CAN controllers came up */
  fsd_hybrid_tick_10hz(&fw->ctx, now_us, (harness_status != FSD_FW_HARNESS_NC) && can_ready, voltage_mv);

  /* Commanded split but the harness driver is not driving the relay */
  if (fw->relay_engaged && !fw->hal.relay_driven()) {
    fsd_fw_relay_malfunction(fw);
  }

  if (!can_ready || harness_status == FSD_FW_HARNESS_NC || fsd_elapsed_us(now_us, fw->vehicle_seen_us) > 1000000U) {
    fw->vehicle_seen = false;
  }
  const bool want = !FSD_PASSIVE_LISTEN_ONLY && fsd_hybrid_want_relay_intercept(&fw->ctx);
#ifdef FSD_BLACK_PANDA
  if (!fw->vehicle_seen) { fw->touch_peak = 0U; }
#endif
  if (!fw->vehicle_seen && fw->vehicle_active) {
    fw->wheel.idle.len = 0U;
    fw->wheel.target = 0U;
    if (fw->wheel.pending) { fw->wheel.blocked = true; }
  }
  const bool standalone = fw->allow_m3_coop && !FSD_PASSIVE_LISTEN_ONLY && (fw->assist_flags & 2U) &&
                          fsd_speed_standalone(&fw->ctx, now_us);
  if (!fw->relay_engaged && !standalone && (fw->vehicle_active || fw->vehicle_pending_ticks)) {
    // A break in the healthy window is not evidence of a cruise exit.
    const bool blocked = fw->wheel.blocked || fw->wheel.pending;
    fsd_fw_stop_vehicle(fw);
    fw->wheel.blocked = blocked;
  }
  if (want && !fw->relay_engaged) {
    fw->vehicle_failed = false;
    fw->relay_engaged_ts_us = now_us;
    fw->relay_settled = false;
  }
  if (!want && fw->relay_engaged) {
    fsd_fw_drop_relay(fw);
  }
  fw->hal.set_relay(want); /* Re-asserted every tick */
  fw->relay_engaged = want && fw->can_ready; /* HAL clears readiness on split failure */
  (void)fsd_fw_relay_settled(fw, now_us);
  // The host can restore preferences well after the relay split. Poll the
  // optional controller without waiting for hardware in the shared ISR.
  if ((fw->relay_engaged || standalone) && !fw->vehicle_failed && !fw->vehicle_active) {
    if (fw->vehicle_pending_ticks) {
      if (fw->hal.vehicle_ready()) {
        fw->vehicle_active = true;
        fw->vehicle_pending_ticks = 0U;
      } else if (--fw->vehicle_pending_ticks == 0U) {
        fw->vehicle_failed = true;
      }
    } else if (fw->assist_flags && fw->vehicle_seen) {
      if (fw->hal.vehicle_bus(true)) {
        fw->vehicle_pending_ticks = 5U;
      } else {
        fw->vehicle_failed = true;
      }
    }
  }
  if (fw->vehicle_active && !fw->vehicle_failed && fw->relay_settled && fw->ctx.intercept_settled &&
      fw->ctx.ignition_drive && (fw->assist_flags & 1U)) {
    FsdCanPacket lamp;
    const bool speed_due = (fw->assist_flags & 2U) && fw->wheel.target && !fw->wheel.blocked &&
                           (fw->wheel.pending || 2U * fw->wheel.target >= fw->ctx.last_di_state.digital_speed_half + 2U);
    if (fsd_ambient_tick(&fw->ambient, &fw->lamp_style, &fw->ctx, now_us, &lamp) &&
        !speed_due && !fw->hal.vehicle_tx_busy()) {
      fsd_fw_vehicle_tx(fw, &lamp);
    }
  }

  fw->tick_div++;
  if (fw->tick_div >= FSD_FW_TICKS_PER_S) {
    fw->tick_div = 0U;
    fw->uptime_s++;
    fw->hal.bootkick(ignition_line || fw->ctx.ignition_drive, fw->recent_host_ping);
    fw->recent_host_ping = false;
  }

  /* Execute a deferred 0xD1 / 0xD8 only after this tick has rechecked the gate. */
  if (fw->pending_maint_req != 0U) {
    const uint8_t req = fw->pending_maint_req;
    fw->pending_maint_req = 0U;
    if (req == FSD_REQ_ENTER_DFU) {
      fw->hal.enter_dfu(fw->pending_dfu_mode);
    } else {
      fw->hal.mcu_reset();
    }
  }
}

/* Host CAN TX (USB EP3 / SPI EP3): permanently rejected, never touches any TX queue */
static inline FsdHostGateResult fsd_fw_on_host_can_write(FsdFw *fw, const uint8_t *data, uint32_t len,
                                                         uint32_t now_us) {
  (void)data;
  (void)len;
  return fsd_hybrid_check_host_cmd(&fw->ctx, FSD_HOST_CMD_WRITE_CAN_TX, now_us);
}

static inline FsdFwStatusV1 fsd_fw_build_status(FsdFw *fw, uint32_t now_us) {
  const FsdHostGateContext g = fsd_hybrid_host_gate_ctx(&fw->ctx, now_us);
  uint16_t flags = 0U;
  if (fw->relay_engaged)                          { flags |= FSD_FW_FLAG_RELAY_ENGAGED; }
  if ((fw->harness_status != FSD_FW_HARNESS_NC) && fw->can_ready) { flags |= FSD_FW_FLAG_HARNESS_READY; }
  if (fw->ctx.ignition_drive)                     { flags |= FSD_FW_FLAG_IGNITION_DRIVE; }
  if (fw->ctx.cfg.enabled != 0U)                  { flags |= FSD_FW_FLAG_COOP_ENABLED; }
  if (fsd_host_maintenance_unlocked(&g))          { flags |= FSD_FW_FLAG_MAINT_UNLOCKED; }
  if (fw->vehicle_active && !fw->vehicle_failed && fw->vehicle_seen) { flags |= (1U << 11); }
  if (fw->vehicle_failed) { flags |= (1U << 12); }
  if (fw->wheel.blocked) { flags |= (1U << 13); }
#ifdef FSD_BLACK_SETTINGS
  if (fsd_black_can_save(fw, now_us)) { flags |= (1U << 14); }
#endif
  if (fw->recent_host_ping)                       { flags |= FSD_FW_FLAG_HOST_PING; }
  if (fw->telem_staged[FSD_FW_TRANSPORT_USB] || fw->telem_staged[FSD_FW_TRANSPORT_SPI]) {
    flags |= FSD_FW_FLAG_TELEM_STAGED;
  }
  if (fw->relay_malfunction_cnt > 0U)             { flags |= FSD_FW_FLAG_RELAY_MALFUNCTION; }
  if (fw->ctx.cfg.nag_mode == (uint8_t)FSD_NAG_MODE_KILL) { flags |= FSD_FW_FLAG_NAG_KILL; }
  if (fw->ctx.cfg.nag_mode == (uint8_t)FSD_NAG_MODE_SL)   { flags |= FSD_FW_FLAG_NAG_SL; }
  if (fw->ctx.cfg.arm_while_ap_active != 0U)              { flags |= FSD_FW_FLAG_ARM_WHILE_AP; }

  FsdFwStatusV1 st;
  memset(&st, 0, sizeof(st));
  st.magic = FSD_FW_STATUS_MAGIC;
  st.version = FSD_FW_STATUS_VERSION;
  st.hw_type = fw->hw_type;
  st.state = (uint8_t)fw->ctx.state;
  st.steer_proto = (uint8_t)fw->ctx.steer_proto;
  st.harness_status = fw->harness_status;
  st.relay_driven = fw->hal.relay_driven() ? 1U : 0U;
  st.fault_mask = fw->ctx.fault_mask;
  st.flags = flags;
  st.can_init_diag = fw->can_init_diag;
  st.voltage_mv = fw->voltage_mv;
  st.uptime_s = fw->uptime_s;
  st.rx_overflow_cnt = fw->rx_overflow_cnt;
  st.tx_overflow_cnt = fw->tx_overflow_cnt;
  st.telem_overflow_cnt = (uint16_t)(fsd_telem_ring_overflow(&fw->ctx.telem_ring) & 0xFFFFU);
  st.steer_evt_overflow_cnt = (uint16_t)(fsd_steer_ring_overflow(&fw->ctx.steer_ring) & 0xFFFFU);
  st.host_rejected_cnt = (uint16_t)(fw->ctx.host_stats.rejected_cnt & 0xFFFFU);
  for (uint32_t i = 0U; i < FSD_FW_BUS_CNT; i++) {
    st.can_rx_cnt[i] = fw->can_rx_cnt[i];
    st.can_fwd_cnt[i] = fw->can_fwd_cnt[i];
  }
  st.crc32 = fsd_crc32((const uint8_t *)&st, offsetof(FsdFwStatusV1, crc32));
  return st;
}

static inline uint32_t fsd_fw_gate_reply(FsdHostGateResult res, uint8_t *resp) {
  resp[0] = (uint8_t)res;
  return 1U;
}

/* Counted permanent rejection for Panda requests that would give the 845 actuation authority */
static inline uint32_t fsd_fw_reject(FsdFw *fw, uint8_t request, uint8_t *resp) {
  fw->ctx.host_stats.rejected_cnt++;
  fw->ctx.host_stats.last_rejected_cmd = request;
  fw->ctx.host_stats.last_error = (uint8_t)FSD_HOST_ERR_DISABLED_IN_ROUTE1;
  return fsd_fw_gate_reply(FSD_HOST_ERR_DISABLED_IN_ROUTE1, resp);
}

static inline uint32_t fsd_fw_copy_chunk(uint8_t *resp, const void *src, uint32_t src_len, uint32_t offset) {
  if (offset >= src_len) {
    return 0U;
  }
  const uint32_t n = ((src_len - offset) < FSD_FW_CTRL_MAX_RESP) ? (src_len - offset) : FSD_FW_CTRL_MAX_RESP;
  memcpy(resp, (const uint8_t *)src + offset, n);
  return n;
}

/*
 * Control transfer handler (host -> device setup: request, param1 = wValue, param2 = wIndex).
 * transport is FSD_FW_TRANSPORT_USB / _SPI; chunked staging is per transport. resp must hold
 * FSD_FW_CTRL_MAX_RESP bytes; returns the response length (<= 64). The transport truncates
 * to the host's wLength / rx_len.
 */
static inline uint32_t fsd_fw_on_host_control(FsdFw *fw, uint8_t transport, uint8_t request, uint16_t param1,
                                              uint16_t param2, uint8_t *resp, uint32_t now_us) {
  FsdHybridContext *ctx = &fw->ctx;
  uint32_t n = 0U;
  if (transport >= FSD_FW_TRANSPORT_CNT) {
    return 0U;
  }
  FsdTelemetryV1 *telem_stage = &fw->telem_stage[transport];
  bool *telem_staged = &fw->telem_staged[transport];

  switch (request) {
    case FSD_REQ_TELEM_READ:
      if (param1 == 0U) {
        *telem_staged = fsd_telem_ring_pop(&ctx->telem_ring, telem_stage);
        n = *telem_staged ? fsd_fw_copy_chunk(resp, telem_stage, sizeof(FsdTelemetryV1), 0U) : 0U;
      } else if ((param1 == 1U) && *telem_staged) {
        n = fsd_fw_copy_chunk(resp, telem_stage, sizeof(FsdTelemetryV1), FSD_FW_TELEM_CHUNK);
      } else {
        n = 0U;
      }
      break;

    case FSD_REQ_STEER_EVT_READ: {
      FsdSteerEventV1 evt;
      n = fsd_steer_ring_pop(&ctx->steer_ring, &evt) ? fsd_fw_copy_chunk(resp, &evt, sizeof(evt), 0U) : 0U;
      break;
    }

    case FSD_REQ_STATUS_READ: {
      const FsdFwStatusV1 st = fsd_fw_build_status(fw, now_us);
      n = fsd_fw_copy_chunk(resp, &st, sizeof(st), 0U);
      break;
    }

    case FSD_REQ_CONFIG_READ:
      n = fsd_fw_copy_chunk(resp, &ctx->cfg, sizeof(FsdHybridConfig), (uint32_t)param1 * FSD_FW_CONFIG_CHUNK);
      break;

    case FSD_REQ_CONFIG_STAGE: {
      FsdHostGateResult res = fsd_hybrid_check_host_cmd(ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, now_us);
      if (res == FSD_HOST_OK) {
        if (((param1 & 1U) != 0U) || (((uint32_t)param1 + 2U) > sizeof(FsdHybridConfig))) {
          res = FSD_HOST_ERR_UNKNOWN_CMD;
        } else {
          uint8_t *dst = (uint8_t *)&fw->cfg_stage;
          fsd_fw_put_u16(&dst[param1], param2);
        }
      }
      n = fsd_fw_gate_reply(res, resp);
      break;
    }

    case FSD_REQ_CONFIG_COMMIT:
      if (!fw->allow_m3_coop && ((fw->cfg_stage.enabled != 0U) ||
                                (fw->cfg_stage.nag_mode != (uint8_t)FSD_NAG_MODE_OFF) ||
                                (fw->cfg_stage.arm_while_ap_active != 0U))) {
        n = fsd_fw_reject(fw, request, resp); /* M2a pass-through lock, even when parked */
      } else {
        n = fsd_fw_gate_reply(fsd_hybrid_update_config_from_host(ctx, &fw->cfg_stage, now_us), resp);
      }
      fw->cfg_stage = ctx->cfg; /* Next staging session starts from the active config */
      break;

    case FSD_REQ_SET_RUNTIME_MODES:
      /* Validate both full-width setup fields before narrowing or changing either mode. */
      if (((param1 > 1U) && (param1 != 0xFFU)) || ((param2 > 2U) && (param2 != 0xFFU))) {
        n = fsd_fw_gate_reply(FSD_HOST_ERR_UNKNOWN_CMD, resp);
      } else if (!fw->allow_m3_coop && ((param1 == 1U) || (param2 == 1U) || (param2 == 2U))) {
        n = fsd_fw_reject(fw, request, resp);
      } else {
        const int8_t coop = (param1 == 0xFFU) ? -1 : (int8_t)param1;
        const int8_t nag = (param2 == 0xFFU) ? -1 : (int8_t)param2;
        n = fsd_fw_gate_reply(fsd_hybrid_set_runtime_modes(ctx, coop, nag, now_us), resp);
        fw->cfg_stage = ctx->cfg;
      }
      break;

    case FSD_REQ_SET_ARM_POLICY:
      /* param1: 0 wait for OEM idle, 1 arm while AP/FSD active, 0xFF unchanged; param2 reserved (0/0xFF) */
      if (((param1 > 1U) && (param1 != 0xFFU)) || ((param2 != 0U) && (param2 != 0xFFU))) {
        n = fsd_fw_gate_reply(FSD_HOST_ERR_UNKNOWN_CMD, resp);
      } else if (!fw->allow_m3_coop && (param1 == 1U)) {
        n = fsd_fw_reject(fw, request, resp);
      } else {
        const uint8_t arm = (param1 == 0xFFU) ? ctx->cfg.arm_while_ap_active : (uint8_t)param1;
        n = fsd_fw_gate_reply(fsd_hybrid_set_arm_policy(ctx, arm, now_us), resp);
        fw->cfg_stage = ctx->cfg;
      }
      break;

#ifdef FSD_BLACK_SETTINGS
    case 0xACU:
      resp[0] = fsd_black_settings_status(fw);
      n = 1U;
      break;
    case 0xADU:
      if (param1 != 0x5253U || param2 != 0U) {
        n = fsd_fw_gate_reply(FSD_HOST_ERR_UNKNOWN_CMD, resp);
      } else if (!fsd_black_can_save(fw, now_us)) {
        n = fsd_fw_gate_reply(FSD_HOST_ERR_LOCKED_DRIVING, resp);
      } else {
        fsd_black_defaults(fw, &ctx->cfg);
        fsd_tesla_nag_reset(&ctx->nag);
        fsd_config_seal(&ctx->cfg);
        fw->cfg_stage = ctx->cfg;
        memset(fw->staging, 0, sizeof(fw->staging));
        n = fsd_fw_gate_reply(FSD_HOST_OK, resp);
      }
      break;
#endif
    case FSD_REQ_ASSIST_READ:
      resp[0] = fw->assist_flags;
      memcpy(resp + 1, fw->offsets, sizeof(fw->offsets));
      n = 1U + sizeof(fw->offsets);
      if (param1 == 1U) {
        memcpy(resp + n, &fw->lamp_style, sizeof(fw->lamp_style));
        n += sizeof(fw->lamp_style);
      }
      break;

    case FSD_REQ_ASSIST_STAGE: {
      const int16_t offset = (int16_t)param2;
      const int target = (int)param1 + offset;
      if ((param1 == 0U) && (param2 == 0U)) {
        memset(fw->staged_offsets[transport], INT8_MAX, sizeof(fw->offsets));
        fw->staged_lamp[transport] = fw->lamp_style;
        fw->staging[transport] = true;
      } else if (fw->staging[transport] && (param1 >= 0x100U) && (param1 <= 0x104U)) {
        if ((param2 > 255U) || ((param1 < 0x102U) && ((param2 > 100U) || (param2 % 5U)))) {
          fw->staging[transport] = false;
        } else {
          ((uint8_t *)&fw->staged_lamp[transport])[param1 - 0x100U] = (uint8_t)param2;
        }
      } else if (!fw->staging[transport] || (param1 < 5U) || (param1 > 145U) || (param1 % 5U) ||
                 (offset < -30) || (offset > 30) || (offset % 5) || (target < 5) || (target > 145)) {
        fw->staging[transport] = false;
      } else {
        fw->staged_offsets[transport][param1 / 5U - 1U] = (int8_t)offset;
      }
      n = fsd_fw_gate_reply(fw->staging[transport] ? FSD_HOST_OK : FSD_HOST_ERR_UNKNOWN_CMD, resp);
      break;
    }

    case FSD_REQ_ASSIST_COMMIT: {
      const bool staged = fw->staging[transport];
      fw->staging[transport] = false;
      const FsdHostGateContext gate = fsd_hybrid_host_gate_ctx(ctx, now_us);
      bool can_edit = fsd_host_maintenance_unlocked(&gate) ||
                      (fw->harness_status == FSD_FW_HARNESS_NC && fw->can_ready);
#ifdef FSD_BLACK_SETTINGS
      can_edit = can_edit || fsd_black_can_save(fw, now_us);
#endif
      const bool changed = memcmp(fw->offsets, fw->staged_offsets[transport], sizeof(fw->offsets)) != 0;
      const bool style_changed = memcmp(&fw->lamp_style, &fw->staged_lamp[transport], sizeof(fw->lamp_style)) != 0;
      if (!staged || (param1 > 3U) || param2) {
        n = fsd_fw_gate_reply(FSD_HOST_ERR_UNKNOWN_CMD, resp);
      } else if (!fw->allow_m3_coop || FSD_PASSIVE_LISTEN_ONLY) {
        n = fsd_fw_reject(fw, request, resp);
      } else if ((style_changed || changed || (param1 & ~fw->assist_flags)) &&
                 !can_edit) {
        n = fsd_fw_gate_reply(FSD_HOST_ERR_LOCKED_DRIVING, resp);
      } else {
        if (fw->vehicle_active && (changed || (fw->assist_flags != param1)) && !fw->hal.cancel_vehicle()) {
          fw->vehicle_failed = true;
        }
        if (!(param1 & 1U)) { fw->ambient = (FsdAmbient){0}; }
        if (changed || !(param1 & 2U)) { fw->wheel = (FsdSpeedWheel){0}; }
        fw->lamp_style = fw->staged_lamp[transport];
        fw->assist_flags = (uint8_t)param1;
        memcpy(fw->offsets, fw->staged_offsets[transport], sizeof(fw->offsets));
        n = fsd_fw_gate_reply(FSD_HOST_OK, resp);
      }
      break;
    }

    case FSD_REQ_GET_MICROS:
      fsd_fw_put_u32(resp, now_us);
      n = 4U;
      break;

    case FSD_REQ_SET_FAN_POWER: {
      const FsdHostGateResult res = fsd_hybrid_check_host_cmd(ctx, FSD_HOST_CMD_SET_FAN_PWM, now_us);
      if (res == FSD_HOST_OK) {
        fw->hal.set_fan_pwm((uint8_t)((param1 > FSD_FW_FAN_MAX_PCT) ? FSD_FW_FAN_MAX_PCT : param1));
      }
      n = fsd_fw_gate_reply(res, resp);
      break;
    }

    case FSD_REQ_GET_FAN_RPM:
      fsd_fw_put_u16(resp, fw->hal.read_fan_rpm());
      n = 2U;
      break;

    case FSD_REQ_MIRROR_RESET:
      fw->hal.mirror_reset_asm(transport);
      n = 0U;
      break;

    case FSD_REQ_GET_HW_TYPE:
      resp[0] = fw->hw_type;
      n = 1U;
      break;

    case FSD_REQ_CAN_HEALTH:
      n = (param1 < FSD_FW_BUS_CNT) ? fw->hal.read_can_health((uint8_t)param1, resp, FSD_FW_CTRL_MAX_RESP) : 0U;
      if (n > FSD_FW_CTRL_MAX_RESP) {
        n = FSD_FW_CTRL_MAX_RESP;
      }
      break;

    case FSD_REQ_GET_UID:
      fw->hal.read_uid(resp);
      n = FSD_FW_UID_LEN;
      break;

    case FSD_REQ_ENTER_DFU: {
      FsdHostGateResult res = fsd_hybrid_check_host_cmd(ctx, FSD_HOST_CMD_ENTER_DFU, now_us);
      if ((res == FSD_HOST_OK) && (param1 > FSD_FW_DFU_SOFTLOADER)) {
        res = FSD_HOST_ERR_UNKNOWN_CMD;
      }
      n = fsd_fw_gate_reply(res, resp);
      if (res == FSD_HOST_OK) {
        fw->pending_maint_req = request; /* the next tick re-checks the gate, then enters DFU */
        fw->pending_dfu_mode = (uint8_t)param1;
      }
      break;
    }

    case FSD_REQ_GET_VERSION:
      n = (uint32_t)(sizeof(FSD_FW_VERSION_STR) - 1U);
      memcpy(resp, FSD_FW_VERSION_STR, n);
      break;

    case FSD_REQ_MCU_RESET: {
      const FsdHostGateResult res = fsd_hybrid_check_host_cmd(ctx, FSD_HOST_CMD_MCU_RESET, now_us);
      n = fsd_fw_gate_reply(res, resp);
      if (res == FSD_HOST_OK) {
        fw->pending_maint_req = request; /* the next tick re-checks the gate, then resets */
      }
      break;
    }

    case FSD_REQ_CLEAR_QUEUE:
      if (param1 == FSD_FW_CLEAR_RX_MIRROR) {
        fw->hal.mirror_clear();
        n = fsd_fw_gate_reply(FSD_HOST_OK, resp);
      } else {
        n = fsd_fw_reject(fw, request, resp); /* TX queues are firmware-owned */
      }
      break;

    case FSD_REQ_HOST_PING:
      fw->recent_host_ping = true; /* bootkick only: no safety, relay or power effect */
      n = 0U;
      break;

    case FSD_REQ_DEBUG_RELAY:
    case FSD_REQ_OBD_MUX:
    case FSD_REQ_SET_SAFETY_MODE:
    case FSD_REQ_SET_BITRATE:
    case FSD_REQ_ALT_EXPERIENCE:
    case FSD_REQ_LOOPBACK:
    case FSD_REQ_POWER_SAVE:
    case FSD_REQ_TX_WHITELIST_A:
    case FSD_REQ_TX_WHITELIST_B:
    case FSD_REQ_DISABLE_HB:
      n = fsd_fw_reject(fw, request, resp);
      break;

    default:
      n = 0U;
      break;
  }
  return n;
}
