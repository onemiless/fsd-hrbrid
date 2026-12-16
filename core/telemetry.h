#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core/config.h"

#define FSD_TELEM_MAGIC 0x4654U /* "FT" */
#define FSD_TELEM_VERSION 1U
#define FSD_TELEM_RING_CAP 16U  /* Power of 2; SPSC lock-free ring */
#define FSD_TELEM_RING_MASK (FSD_TELEM_RING_CAP - 1U)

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
  uint16_t reserved;
  uint32_t rx_invalid_cnt;
  uint32_t host_rejected_cnt;
  uint32_t host_overflow_cnt;

  uint32_t crc32;
} FsdTelemetryV1;

typedef struct {
  FsdTelemetryV1 buf[FSD_TELEM_RING_CAP];
  volatile uint32_t head;
  volatile uint32_t tail;
  uint32_t overflow_cnt;
  uint32_t seq_cnt;
} FsdTelemetryRing;

static inline void fsd_telem_ring_init(FsdTelemetryRing *ring) {
  ring->head = 0U;
  ring->tail = 0U;
  ring->overflow_cnt = 0U;
  ring->seq_cnt = 0U;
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
  const uint32_t next_head = (ring->head + 1U) & FSD_TELEM_RING_MASK;
  if (next_head == ring->tail) {
    ring->overflow_cnt++;
    return false;
  }
  pkt->magic = FSD_TELEM_MAGIC;
  pkt->version = FSD_TELEM_VERSION;
  pkt->seq = ++ring->seq_cnt;
  pkt->host_overflow_cnt = ring->overflow_cnt;
  pkt->crc32 = fsd_telem_compute_crc(pkt);
  ring->buf[ring->head] = *pkt;
  ring->head = next_head;
  return true;
}

static inline bool fsd_telem_ring_pop(FsdTelemetryRing *ring, FsdTelemetryV1 *out) {
  if (ring->tail == ring->head) {
    return false;
  }
  *out = ring->buf[ring->tail];
  ring->tail = (ring->tail + 1U) & FSD_TELEM_RING_MASK;
  return true;
}
