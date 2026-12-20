/*
 * M1 offline replay FFI: thin C ABI over FsdHybridContext for Python ctypes.
 *
 * Build (see tools/check.sh step 5):
 *   gcc -std=c99 -O2 -fPIC -shared -Wall -Wextra -Werror -Wpedantic -Wshadow \
 *       -I. tools/hybrid_ffi.c -o .build/libfsd_hybrid.so -lm
 *
 * Host-only: never linked into Panda firmware. Zero openpilot dependencies.
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "core/hybrid_fsm.h"

#if defined(__GNUC__)
#define FSD_FFI_EXPORT __attribute__((visibility("default")))
#else
#define FSD_FFI_EXPORT
#endif

FSD_FFI_EXPORT uint32_t fsd_ffi_ctx_size(void) {
  return (uint32_t)sizeof(FsdHybridContext);
}

FSD_FFI_EXPORT uint32_t fsd_ffi_telemetry_size(void) {
  return (uint32_t)sizeof(FsdTelemetryV1);
}

FSD_FFI_EXPORT uint32_t fsd_ffi_telemetry_crc_offset(void) {
  return (uint32_t)offsetof(FsdTelemetryV1, crc32);
}

/* Offline profiles: 0 pass-through, 1 M3 defaults, 2 M3.2.2 baseline. */
FSD_FFI_EXPORT void *fsd_ffi_create(int profile) {
  FsdHybridContext *ctx = (FsdHybridContext *)malloc(sizeof(FsdHybridContext));
  if (ctx == NULL) {
    return NULL;
  }
  FsdHybridConfig cfg = (profile != 0) ? fsd_config_default_m3() : fsd_config_default_passthrough();
  if (profile == 2) {
    /* Preserve the M3.2.2 response for offline A/B comparisons. */
    cfg.coop_max_lat_accel_mps2 = 1.5f;
    cfg.slew_gain_away_deg_s_nm = 100.0f;
    fsd_config_seal(&cfg);
  }
  fsd_hybrid_init(ctx, &cfg);
  return ctx;
}

FSD_FFI_EXPORT void fsd_ffi_destroy(void *ctx) {
  free(ctx);
}

/*
 * Re-initializes the context with a sealed config. Returns 0 on success,
 * -1 if cfg fails fsd_config_validate (context left untouched).
 */
FSD_FFI_EXPORT int fsd_ffi_set_config(void *ctx, const FsdHybridConfig *cfg) {
  if ((ctx == NULL) || !fsd_config_validate(cfg)) {
    return -1;
  }
  fsd_hybrid_init((FsdHybridContext *)ctx, cfg);
  return 0;
}

/*
 * Runs fsd_hybrid_process_rx_and_fwd on one classic CAN frame (len <= 8).
 * data_inout is overwritten with the forwarded payload. Returns the
 * destination bus (0, 2) or -1 (relay closed / not forwarded).
 */
FSD_FFI_EXPORT int fsd_ffi_process_frame(void *ctx, uint32_t ts_us, uint8_t bus, uint16_t addr, uint8_t len,
                                         uint8_t *data_inout, int *out_modified) {
  if (out_modified != NULL) {
    *out_modified = 0;
  }
  if ((ctx == NULL) || (data_inout == NULL) || (len > 8U)) {
    return FSD_BUS_DROP;
  }
  FsdCanPacket pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.addr = addr;
  pkt.bus = bus;
  pkt.len = len;
  pkt.ts_us = ts_us;
  memcpy(pkt.data, data_inout, len);

  const int dest = fsd_hybrid_process_rx_and_fwd((FsdHybridContext *)ctx, &pkt);

  if (out_modified != NULL) {
    *out_modified = (memcmp(pkt.data, data_inout, len) != 0) ? 1 : 0;
  }
  memcpy(data_inout, pkt.data, len);
  return dest;
}

FSD_FFI_EXPORT void fsd_ffi_tick_10hz(void *ctx, uint32_t now_us, int harness_ready, uint16_t voltage_mv) {
  if (ctx == NULL) {
    return;
  }
  fsd_hybrid_tick_10hz((FsdHybridContext *)ctx, now_us, harness_ready != 0, voltage_mv);
}

FSD_FFI_EXPORT int fsd_ffi_pop_telemetry(void *ctx, FsdTelemetryV1 *out) {
  if ((ctx == NULL) || (out == NULL)) {
    return 0;
  }
  return fsd_telem_ring_pop(&((FsdHybridContext *)ctx)->telem_ring, out) ? 1 : 0;
}

FSD_FFI_EXPORT int fsd_ffi_telemetry_verify(const FsdTelemetryV1 *pkt) {
  return ((pkt != NULL) && fsd_telem_verify(pkt)) ? 1 : 0;
}

FSD_FFI_EXPORT uint32_t fsd_ffi_steer_event_size(void) {
  return (uint32_t)sizeof(FsdSteerEventV1);
}

FSD_FFI_EXPORT uint32_t fsd_ffi_steer_event_crc_offset(void) {
  return (uint32_t)offsetof(FsdSteerEventV1, crc32);
}

/* Pops one per-forwarded-0x488 steering event; returns 1 if one was available */
FSD_FFI_EXPORT int fsd_ffi_pop_steer_event(void *ctx, FsdSteerEventV1 *out) {
  if ((ctx == NULL) || (out == NULL)) {
    return 0;
  }
  return fsd_steer_ring_pop(&((FsdHybridContext *)ctx)->steer_ring, out) ? 1 : 0;
}

FSD_FFI_EXPORT int fsd_ffi_steer_event_verify(const FsdSteerEventV1 *evt) {
  return ((evt != NULL) && fsd_steer_evt_verify(evt)) ? 1 : 0;
}

FSD_FFI_EXPORT uint32_t fsd_ffi_steer_event_overflow(void *ctx) {
  return (ctx == NULL) ? 0U : fsd_steer_ring_overflow(&((FsdHybridContext *)ctx)->steer_ring);
}

FSD_FFI_EXPORT int fsd_ffi_get_state(void *ctx) {
  return (ctx == NULL) ? -1 : (int)((FsdHybridContext *)ctx)->state;
}

FSD_FFI_EXPORT uint32_t fsd_ffi_get_fault_mask(void *ctx) {
  return (ctx == NULL) ? 0U : ((FsdHybridContext *)ctx)->fault_mask;
}

FSD_FFI_EXPORT int fsd_ffi_want_relay(void *ctx) {
  return ((ctx != NULL) && fsd_hybrid_want_relay_intercept((FsdHybridContext *)ctx)) ? 1 : 0;
}

FSD_FFI_EXPORT float fsd_ffi_get_override_deg(void *ctx) {
  return (ctx == NULL) ? 0.0f : ((FsdHybridContext *)ctx)->coop.angle_override_deg;
}

/* ISO 11270 absolute angle & per-frame delta bounds at v_min, for offline jerk checks */
FSD_FFI_EXPORT void fsd_ffi_iso_bounds(float v_min_mps, float *max_angle_deg, float *max_delta_deg) {
  float a = 0.0f;
  float d = 0.0f;
  fsd_iso_angle_bounds_deg(v_min_mps, &a, &d);
  if (max_angle_deg != NULL) {
    *max_angle_deg = a;
  }
  if (max_delta_deg != NULL) {
    *max_delta_deg = d;
  }
}
