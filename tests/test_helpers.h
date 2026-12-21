#pragma once

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core/hybrid_fsm.h"

#define ASSERT_TRUE(cond) do { \
  if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    exit(1); \
  } \
} while (0)

#define ASSERT_EQ(a, b) do { \
  long long _va = (long long)(a); \
  long long _vb = (long long)(b); \
  if (_va != _vb) { \
    fprintf(stderr, "FAIL %s:%d: %s (%lld) != %s (%lld)\n", __FILE__, __LINE__, #a, _va, #b, _vb); \
    exit(1); \
  } \
} while (0)

#define ASSERT_NEAR(a, b, tol) do { \
  float _va = (float)(a); \
  float _vb = (float)(b); \
  float _vt = (float)(tol); \
  if (fabsf(_va - _vb) > _vt) { \
    fprintf(stderr, "FAIL %s:%d: %s (%.4f) != %s (%.4f) within %.4f\n", __FILE__, __LINE__, #a, _va, #b, _vb, _vt); \
    exit(1); \
  } \
} while (0)

typedef struct {
  uint8_t cnt_488;
  uint8_t cnt_2b9;
  uint8_t cnt_39b;
  uint8_t cnt_370;
  uint8_t cnt_257;
  uint8_t cnt_155;
  uint8_t cnt_145;
  uint8_t cnt_286;
  uint8_t cnt_118;
  uint8_t cnt_311;
  uint8_t cnt_221;
  uint32_t now_us;
  bool suppress_3bit_marker; /* Encode 3-bit 0x488 but never send the 0x489 fingerprint */
} TestBusSim;

static inline FsdCanPacket make_0x488(float phys_angle_deg, uint8_t raw_ctrl_type, bool three_bit,
                                      uint8_t haptic, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_DAS_STEERING_CTRL;
  p.bus = FSD_BUS_AP_PARTY;
  p.len = 4U;
  p.ts_us = ts_us;

  const float can_01deg_f = -phys_angle_deg * 10.0f;
  const int32_t can_01deg = (int32_t)((can_01deg_f >= 0.0f) ? (can_01deg_f + 0.5f) : (can_01deg_f - 0.5f));
  const int32_t raw_angle = fsd_clampi(can_01deg + FSD_STEERING_ZERO_RAW, 0, 32767);
  p.data[0] = (uint8_t)(((uint32_t)(haptic & 1U) << 7U) | (((uint32_t)raw_angle >> 8U) & 0x7FU));
  p.data[1] = (uint8_t)((uint32_t)raw_angle & 0xFFU);
  p.data[2] = three_bit
                ? (uint8_t)(((raw_ctrl_type & 0x07U) << 5U) | (cnt & 0x0FU))
                : (uint8_t)(((raw_ctrl_type & 0x03U) << 6U) | (cnt & 0x0FU));
  p.data[3] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x370(float phys_sas_deg, float phys_torque_nm, uint8_t hands_on,
                                      uint8_t eac_status, uint8_t eac_err, bool fault, bool sas_qf,
                                      uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_EPAS_SYS_STATUS;
  p.bus = FSD_BUS_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  const int32_t can_sas = (int32_t)lroundf(-phys_sas_deg * 10.0f) + FSD_EPAS_SAS_ZERO_RAW;
  const int32_t can_tq = (int32_t)lroundf(-phys_torque_nm * 100.0f) + FSD_EPAS_TORQUE_ZERO_RAW;
  p.data[0] = (uint8_t)((fault ? (1U << 2U) : 0U) | (sas_qf ? (1U << 4U) : 0U));
  p.data[2] = (uint8_t)(((eac_err & 0x0FU) << 4U) | (((uint32_t)can_tq >> 8U) & 0x0FU));
  p.data[3] = (uint8_t)((uint32_t)can_tq & 0xFFU);
  p.data[4] = (uint8_t)(((hands_on & 0x03U) << 6U) | (((uint32_t)can_sas >> 8U) & 0x3FU));
  p.data[5] = (uint8_t)((uint32_t)can_sas & 0xFFU);
  p.data[6] = (uint8_t)(((eac_status & 0x07U) << 5U) | (cnt & 0x0FU));
  p.data[7] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x2b9(float set_speed_kph, uint8_t acc_state, uint8_t aeb_event,
                                      float accel_min, float accel_max, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_DAS_CONTROL;
  p.bus = FSD_BUS_AP_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  const uint16_t raw_spd = (uint16_t)lroundf(set_speed_kph * 10.0f);
  const uint16_t raw_amin = (uint16_t)lroundf((accel_min + 15.0f) / 0.04f);
  const uint16_t raw_amax = (uint16_t)lroundf((accel_max + 15.0f) / 0.04f);
  p.data[0] = (uint8_t)(raw_spd & 0xFFU);
  p.data[1] = (uint8_t)(((acc_state & 0x0FU) << 4U) | ((raw_spd >> 8U) & 0x0FU));
  p.data[2] = (uint8_t)(aeb_event & 0x03U);
  p.data[4] = (uint8_t)((raw_amin & 0x1FU) << 3U);
  p.data[5] = (uint8_t)(((raw_amax & 0x0FU) << 4U) | ((raw_amin >> 5U) & 0x0FU));
  p.data[6] = (uint8_t)(((cnt & 0x07U) << 5U) | ((raw_amax >> 4U) & 0x1FU));
  p.data[7] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x39b(uint8_t ap_state, uint8_t alc_state, uint8_t hands_on_state,
                                      uint8_t bsm_l, uint8_t bsm_r, uint8_t speed_limit_kph,
                                      uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_DAS_STATUS;
  p.bus = FSD_BUS_AP_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  p.data[0] = (uint8_t)((ap_state & 0x0FU) | ((bsm_l & 0x03U) << 4U) | ((bsm_r & 0x03U) << 6U));
  p.data[1] = (uint8_t)((speed_limit_kph / 5U) & 0x1FU);
  p.data[5] = (uint8_t)(((hands_on_state & 0x0FU) << 2U) | ((alc_state & 0x03U) << 6U));
  p.data[6] = (uint8_t)(((cnt & 0x0FU) << 4U) | ((alc_state >> 2U) & 0x07U));
  p.data[7] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x257(float speed_mps, bool gas_pressed, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_DI_SPEED;
  p.bus = FSD_BUS_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  const float speed_kph = speed_mps * 3.6f;
  const uint16_t raw = (uint16_t)lroundf((speed_kph + 40.0f) / 0.08f);
  p.data[1] = (uint8_t)(((raw & 0x0FU) << 4U) | (cnt & 0x0FU));
  p.data[2] = (uint8_t)((raw >> 4U) & 0xFFU);
  p.data[4] = gas_pressed ? (1U << 2U) : 0U;
  p.data[0] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x155(float speed_mps, bool qf, bool standstill, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_ESP_B;
  p.bus = FSD_BUS_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  const uint16_t raw = (uint16_t)lroundf((speed_mps * 3.6f) / 0.5f);
  p.data[5] = (uint8_t)((qf ? 1U : 0U) | (standstill ? 2U : 0U) | ((raw & 0x3FU) << 2U));
  p.data[6] = (uint8_t)(((cnt & 0x0FU) << 4U) | ((raw >> 6U) & 0x0FU));
  p.data[7] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x145(uint8_t brake_apply, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_ESP_STATUS;
  p.bus = FSD_BUS_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  p.data[1] = (uint8_t)(cnt & 0x0FU);
  p.data[3] = (uint8_t)((brake_apply & 0x03U) << 5U);
  p.data[0] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x286(uint8_t cruise_state, uint8_t autopark_state, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_DI_STATE;
  p.bus = FSD_BUS_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  p.data[1] = (uint8_t)(((cruise_state & 0x07U) << 4U) | (cnt & 0x0FU));
  p.data[3] = (uint8_t)((autopark_state & 0x0FU) << 1U);
  p.data[0] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x118(uint8_t gear, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_DI_SYSTEM_STATUS;
  p.bus = FSD_BUS_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  p.data[1] = (uint8_t)(cnt & 0x0FU);
  p.data[2] = (uint8_t)((gear & 0x07U) << 5U);
  p.data[0] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x311(uint8_t left_blinker, uint8_t right_blinker, bool buckled,
                                      bool door_open, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_UI_WARNING;
  p.bus = FSD_BUS_PARTY;
  p.len = 7U;
  p.ts_us = ts_us;

  p.data[1] = (uint8_t)((cnt & 0x0FU) | (buckled ? (1U << 5U) : 0U));
  p.data[3] = (uint8_t)((left_blinker & 0x03U) | ((right_blinker & 0x03U) << 2U) | (door_open ? (1U << 4U) : 0U));
  p.data[0] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline FsdCanPacket make_0x221(uint8_t power_state, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_LV_POWER_STATE;
  p.bus = FSD_BUS_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;

  p.data[0] = (uint8_t)((power_state & 0x03U) << 5U);
  p.data[6] = (uint8_t)((cnt & 0x0FU) << 4U);
  p.data[7] = fsd_tesla_compute_checksum(&p);
  return p;
}

static inline void sim_feed_healthy_cycle(FsdHybridContext *ctx, TestBusSim *sim,
                                          float v_mps, float sas_deg, float torque_nm,
                                          uint8_t hands_on, uint8_t eac_status,
                                          uint8_t ap_state, uint8_t cruise_state, uint8_t acc_state,
                                          uint8_t aeb_event, uint8_t gear, uint8_t brake_apply,
                                          float fsd_angle_deg, uint8_t raw_ctrl_type, bool three_bit,
                                          FsdCanPacket *out_488, int *out_488_dest) {
  sim->now_us += 20000U; /* 20 ms step (50 Hz) */

  if (three_bit && !sim->suppress_3bit_marker) {
    FsdCanPacket marker = {.addr = FSD_CAN_ID_DAS_REDUNDANT_BRK, .bus = FSD_BUS_AP_PARTY, .len = 8U, .ts_us = sim->now_us};
    (void)fsd_hybrid_process_rx_and_fwd(ctx, &marker);
  }

  FsdCanPacket p221 = make_0x221(3U, sim->cnt_221++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p221);

  FsdCanPacket p118 = make_0x118(gear, sim->cnt_118++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p118);

  FsdCanPacket p257 = make_0x257(v_mps, false, sim->cnt_257++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p257);

  FsdCanPacket p155 = make_0x155(v_mps, true, v_mps <= 0.05f, sim->cnt_155++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p155);

  FsdCanPacket p145 = make_0x145(brake_apply, sim->cnt_145++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p145);

  FsdCanPacket p286 = make_0x286(cruise_state, 0U, sim->cnt_286++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p286);

  FsdCanPacket p370 = make_0x370(sas_deg, torque_nm, hands_on, eac_status, 0U, false, true,
                                 sim->cnt_370++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p370);

  FsdCanPacket p2b9 = make_0x2b9(90.0f, acc_state, aeb_event, -0.5f, 0.5f, sim->cnt_2b9++ & 0x07U, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p2b9);

  FsdCanPacket p39b = make_0x39b(ap_state, 0U, 0U, 0U, 0U, 80U, sim->cnt_39b++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p39b);

  FsdCanPacket p488 = make_0x488(fsd_angle_deg, raw_ctrl_type, three_bit, 0U, sim->cnt_488++ & 0x0FU, sim->now_us);
  const int dest = fsd_hybrid_process_rx_and_fwd(ctx, &p488);
  if (out_488 != NULL) {
    *out_488 = p488;
  }
  if (out_488_dest != NULL) {
    *out_488_dest = dest;
  }
}

/* Validated (checksum + consecutive counter) 0x221 frame */
static inline void sim_feed_0x221(FsdHybridContext *ctx, TestBusSim *sim, uint8_t power_state) {
  FsdCanPacket p221 = make_0x221(power_state, sim->cnt_221++ & 0x0FU, sim->now_us);
  (void)fsd_hybrid_process_rx_and_fwd(ctx, &p221);
}

static inline void sim_arm_to_passthrough_at_speed(FsdHybridContext *ctx, TestBusSim *sim, float v_mps) {
  for (int i = 0; i < 46; i++) {
    sim_feed_healthy_cycle(ctx, sim, v_mps, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                           FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
    if ((i % 5) == 0) {
      fsd_hybrid_tick_10hz(ctx, sim->now_us, true, 13800U);
    }
  }
  fsd_hybrid_tick_10hz(ctx, sim->now_us, true, 13800U);
  ASSERT_EQ(ctx->state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx->steer_proto, sim->suppress_3bit_marker ? FSD_STEER_PROTO_UNKNOWN : FSD_STEER_PROTO_THREE_BIT);
  ASSERT_TRUE(fsd_hybrid_want_relay_intercept(ctx));
  ASSERT_TRUE(ctx->intercept_settled);
  ASSERT_TRUE(ctx->last_tx_angle_valid);
}

static inline void sim_ramp_speed(FsdHybridContext *ctx, TestBusSim *sim, float v_from, float v_to) {
  const int steps = 25;
  for (int i = 1; i <= steps; i++) {
    const float v = v_from + ((v_to - v_from) * ((float)i / (float)steps));
    sim_feed_healthy_cycle(ctx, sim, v, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                           FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
    if ((i % 5) == 0) {
      fsd_hybrid_tick_10hz(ctx, sim->now_us, true, 13800U);
    }
  }
}
