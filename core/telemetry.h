#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core/config.h"

#define FSD_TELEM_MAGIC 0x4654U /* "FT" */
#define FSD_TELEM_VERSION 2U
#define FSD_TELEM_RING_CAP 16U  /* Power of 2; SPSC lock-free ring */
#define FSD_TELEM_RING_MASK (FSD_TELEM_RING_CAP - 1U)

#define FSD_STEER_EVT_MAGIC 0x4653U /* "FS" */
#define FSD_STEER_EVT_VERSION 1U
#define FSD_STEER_EVT_RING_CAP 64U  /* Power of 2; SPSC lock-free ring */
#define FSD_STEER_EVT_RING_MASK (FSD_STEER_EVT_RING_CAP - 1U)

/*
 * SPSC release-acquire atomic helpers (C99-compatible on GCC, Clang, and ARM Cortex-M4/M7).
 * Producer writes the payload slot then release-stores head; consumer acquire-loads head,
 * copies the slot, then release-stores tail; producer acquire-loads tail before overwriting.
 */
#if defined(__GNUC__) || defined(__clang__)
#define FSD_ATOMIC_LOAD_RELAXED(ptr)        __atomic_load_n((ptr), __ATOMIC_RELAXED)
#define FSD_ATOMIC_LOAD_ACQUIRE(ptr)        __atomic_load_n((ptr), __ATOMIC_ACQUIRE)
#define FSD_ATOMIC_STORE_RELAXED(ptr, val)  __atomic_store_n((ptr), (val), __ATOMIC_RELAXED)
#define FSD_ATOMIC_STORE_RELEASE(ptr, val)  __atomic_store_n((ptr), (val), __ATOMIC_RELEASE)
#else
#error "FSD_ATOMIC_*: unsupported compiler (requires GCC/Clang __atomic builtins)"
#endif

/* Telemetry boolean flags bitmask */
#define FSD_TFLAG_RELAY_INTERCEPT (1U << 0)
#define FSD_TFLAG_IGNITION_DRIVE  (1U << 1)
#define FSD_TFLAG_BRAKE_PRESSED   (1U << 2)
#define FSD_TFLAG_GAS_PRESSED     (1U << 3)
#define FSD_TFLAG_STANDSTILL      (1U << 4)
#define FSD_TFLAG_AEB_ACTIVE      (1U << 5)
#define FSD_TFLAG_STOCK_PARKING   (1U << 6)
#define FSD_TFLAG_COOP_ENABLED    (1U << 7)
#define FSD_TFLAG_MAINT_UNLOCKED  (1U << 8)
#define FSD_TFLAG_MODIFIED_0X488  (1U << 9)

/* Why a forwarded 0x488 was (or was not) cooperatively modified */
typedef enum {
  FSD_GUARD_NONE = 0U,            /* Eligible (modified, or below deadzone in PASSTHROUGH) */
  FSD_GUARD_BAD_CHECKSUM = 1U,
  FSD_GUARD_PROTO_UNKNOWN = 2U,
  FSD_GUARD_ELK = 3U,
  FSD_GUARD_AEB = 4U,             /* DAS_aebEvent != 0 (active, fault or SNA) */
  FSD_GUARD_AUTOPARK = 5U,
  FSD_GUARD_SUMMON = 6U,
  FSD_GUARD_BRAKE = 7U,
  FSD_GUARD_DRIVER_OVERRIDE = 8U, /* Hard torque or hands-on level 3 */
  FSD_GUARD_REENTRY_LATCH = 9U,
  FSD_GUARD_CONFIG_DISABLED = 10U,
  FSD_GUARD_RX_STALE = 11U,       /* Invalid or past per-message coop deadline */
  FSD_GUARD_AP_INACTIVE = 12U,
  FSD_GUARD_CTRL_INELIGIBLE = 13U,
  FSD_GUARD_EPAS_INACTIVE = 14U,
  FSD_GUARD_STANDSTILL = 15U,
  FSD_GUARD_HIGH_G = 16U,         /* OEM at ISO limit: unmodified */
  FSD_GUARD_HIGH_G_WITHDRAW = 17U,/* Near ISO limit: smooth forced return */
  FSD_GUARD_NO_TX_REF = 18U,
  FSD_GUARD_LIMITER_FAULT = 19U,
  FSD_GUARD_FORCE_RETURN = 20U,   /* Intervention timeout latch */
  FSD_GUARD_FWD_TX_FAILED = 21U,  /* Forward TX enqueue failed -> dropped + FAULT_BYPASS */
  FSD_GUARD_FWD_TX_ABORTED = 22U  /* In-flight forward TX canceled on relay drop */
} FsdGuardReason;

/*
 * Fixed-layout read-only telemetry snapshot streamed from Panda to C3 845.
 * Carries lateral, longitudinal, and detected ADAS/vehicle signals for live
 * plotting and synchronized dashcam replay.
 */
typedef struct {
  uint16_t magic;
  uint8_t version;
  uint8_t state;                  /* FsdHybridState */
  uint32_t seq;
  uint32_t ts_us;
  uint32_t fault_mask;            /* FsdFaultBits */
  uint16_t flags;                 /* FSD_TFLAG_* */
  uint8_t steer_proto;            /* FsdSteerProtocol */
  uint8_t steer_ctrl_type;        /* Normalized FsdSteerCtrlType */

  /* Lateral channels */
  float fsd_angle_deg;
  float out_angle_deg;
  float override_angle_deg;
  float meas_angle_deg;
  float driver_torque_nm;

  /* Longitudinal channels (read-only monitoring in M0-M3) */
  float v_ego_mps;
  float v_esp_mps;
  float das_set_speed_kph;
  float das_accel_min_mps2;
  float das_accel_max_mps2;

  /* Detected ADAS / vehicle state channels */
  uint8_t das_autopilot_state;
  uint8_t das_alc_state;
  uint8_t das_hands_on_state;
  uint8_t das_acc_state;
  uint8_t das_aeb_event;
  uint8_t epas_hands_on_level;
  uint8_t epas_eac_status;
  uint8_t epas_eac_error;
  uint8_t gear;
  uint8_t blinkers;               /* bit0=left, bit1=right */
  uint8_t blindspot;              /* bits[1:0]=left, bits[3:2]=right */
  uint8_t fused_speed_limit_kph;

  /* Panda health & isolation diagnostics */
  uint16_t voltage_mv;
  uint8_t accel_pedal_pos_pct;    /* 0x118 DI_accelPedalPos rounded %, 255 = SNA */
  uint8_t speed_units_kph;        /* 0x286 DI_speedUnits: 0 = MPH, 1 = KPH */
  uint32_t rx_invalid_cnt;
  uint32_t host_rejected_cnt;
  uint32_t host_overflow_cnt;

  uint32_t crc32;
} FsdTelemetryV1;

/* Per-forwarded-0x488 (50 Hz) steering decision event; angles physical left-positive */
typedef struct {
  uint16_t magic;
  uint8_t version;
  uint8_t state;                  /* FsdHybridState after the decision */
  uint32_t seq;
  uint32_t ts_us;
  uint8_t counter;
  uint8_t guard_reason;           /* FsdGuardReason */
  int8_t dest_bus;
  uint8_t modified;
  uint8_t steer_proto;
  uint8_t ctrl_type;              /* Normalized FsdSteerCtrlType */
  uint16_t steer_diag; /* bit 15 valid, bits 0..2 cap/ISO/final clamp, bits 4..5 hands-on */
  int16_t orig_angle_01deg;
  int16_t out_angle_01deg;
  int16_t override_01deg;
  int16_t meas_angle_01deg;
  int16_t driver_torque_cnm;
  uint16_t v_ego_cms;
  uint32_t crc32;
} FsdSteerEventV1;

typedef struct {
  FsdSteerEventV1 buf[FSD_STEER_EVT_RING_CAP];
  uint32_t head;
  uint32_t tail;
  uint32_t overflow_cnt;
  uint32_t seq_cnt;
} FsdSteerEventRing;

typedef struct {
  FsdTelemetryV1 buf[FSD_TELEM_RING_CAP];
  uint32_t head;
  uint32_t tail;
  uint32_t overflow_cnt;
  uint32_t seq_cnt;
} FsdTelemetryRing;

static inline void fsd_telem_ring_init(FsdTelemetryRing *ring) {
  FSD_ATOMIC_STORE_RELAXED(&ring->head, 0U);
  FSD_ATOMIC_STORE_RELAXED(&ring->tail, 0U);
  FSD_ATOMIC_STORE_RELAXED(&ring->overflow_cnt, 0U);
  ring->seq_cnt = 0U;
}

static inline uint32_t fsd_telem_ring_overflow(const FsdTelemetryRing *ring) {
  return FSD_ATOMIC_LOAD_RELAXED(&ring->overflow_cnt);
}

static inline uint32_t fsd_telem_compute_crc(const FsdTelemetryV1 *pkt) {
  return fsd_crc32((const uint8_t *)pkt, offsetof(FsdTelemetryV1, crc32));
}

static inline bool fsd_telem_verify(const FsdTelemetryV1 *pkt) {
  if ((pkt->magic != FSD_TELEM_MAGIC) || (pkt->version != FSD_TELEM_VERSION)) {
    return false;
  }
  return pkt->crc32 == fsd_telem_compute_crc(pkt);
}

/* Non-blocking push: if 845 stops draining, drops silently and never stalls CAN */
static inline bool fsd_telem_ring_push(FsdTelemetryRing *ring, FsdTelemetryV1 *pkt) {
  const uint32_t head = FSD_ATOMIC_LOAD_RELAXED(&ring->head);
  const uint32_t tail = FSD_ATOMIC_LOAD_ACQUIRE(&ring->tail);
  const uint32_t next_head = (head + 1U) & FSD_TELEM_RING_MASK;
  if (next_head == tail) {
    const uint32_t ovf = FSD_ATOMIC_LOAD_RELAXED(&ring->overflow_cnt) + 1U;
    FSD_ATOMIC_STORE_RELAXED(&ring->overflow_cnt, ovf);
    return false;
  }
  pkt->magic = FSD_TELEM_MAGIC;
  pkt->version = FSD_TELEM_VERSION;
  pkt->seq = ++ring->seq_cnt;
  pkt->host_overflow_cnt = FSD_ATOMIC_LOAD_RELAXED(&ring->overflow_cnt);
  pkt->crc32 = fsd_telem_compute_crc(pkt);
  ring->buf[head] = *pkt;
  FSD_ATOMIC_STORE_RELEASE(&ring->head, next_head);
  return true;
}

static inline bool fsd_telem_ring_pop(FsdTelemetryRing *ring, FsdTelemetryV1 *out) {
  const uint32_t tail = FSD_ATOMIC_LOAD_RELAXED(&ring->tail);
  const uint32_t head = FSD_ATOMIC_LOAD_ACQUIRE(&ring->head);
  if (tail == head) {
    return false;
  }
  *out = ring->buf[tail];
  FSD_ATOMIC_STORE_RELEASE(&ring->tail, (tail + 1U) & FSD_TELEM_RING_MASK);
  return true;
}

static inline void fsd_steer_ring_init(FsdSteerEventRing *ring) {
  FSD_ATOMIC_STORE_RELAXED(&ring->head, 0U);
  FSD_ATOMIC_STORE_RELAXED(&ring->tail, 0U);
  FSD_ATOMIC_STORE_RELAXED(&ring->overflow_cnt, 0U);
  ring->seq_cnt = 0U;
}

static inline uint32_t fsd_steer_ring_overflow(const FsdSteerEventRing *ring) {
  return FSD_ATOMIC_LOAD_RELAXED(&ring->overflow_cnt);
}

static inline uint32_t fsd_steer_evt_compute_crc(const FsdSteerEventV1 *evt) {
  return fsd_crc32((const uint8_t *)evt, offsetof(FsdSteerEventV1, crc32));
}

static inline bool fsd_steer_evt_verify(const FsdSteerEventV1 *evt) {
  if ((evt->magic != FSD_STEER_EVT_MAGIC) || (evt->version != FSD_STEER_EVT_VERSION)) {
    return false;
  }
  return evt->crc32 == fsd_steer_evt_compute_crc(evt);
}

/* Non-blocking push: drops on full (overflow_cnt++) and never stalls CAN forwarding */
static inline bool fsd_steer_ring_push(FsdSteerEventRing *ring, FsdSteerEventV1 *evt) {
  const uint32_t head = FSD_ATOMIC_LOAD_RELAXED(&ring->head);
  const uint32_t tail = FSD_ATOMIC_LOAD_ACQUIRE(&ring->tail);
  const uint32_t next_head = (head + 1U) & FSD_STEER_EVT_RING_MASK;
  if (next_head == tail) {
    const uint32_t ovf = FSD_ATOMIC_LOAD_RELAXED(&ring->overflow_cnt) + 1U;
    FSD_ATOMIC_STORE_RELAXED(&ring->overflow_cnt, ovf);
    return false;
  }
  evt->magic = FSD_STEER_EVT_MAGIC;
  evt->version = FSD_STEER_EVT_VERSION;
  evt->seq = ++ring->seq_cnt;
  evt->crc32 = fsd_steer_evt_compute_crc(evt);
  ring->buf[head] = *evt;
  FSD_ATOMIC_STORE_RELEASE(&ring->head, next_head);
  return true;
}

static inline bool fsd_steer_ring_pop(FsdSteerEventRing *ring, FsdSteerEventV1 *out) {
  const uint32_t tail = FSD_ATOMIC_LOAD_RELAXED(&ring->tail);
  const uint32_t head = FSD_ATOMIC_LOAD_ACQUIRE(&ring->head);
  if (tail == head) {
    return false;
  }
  *out = ring->buf[tail];
  FSD_ATOMIC_STORE_RELEASE(&ring->tail, (tail + 1U) & FSD_STEER_EVT_RING_MASK);
  return true;
}
