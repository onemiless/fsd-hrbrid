/*
 * Unit tests for the Panda-side Tesla hands-on nag module (core/tesla_nag.h):
 * TeslaKillNag (static torsion-torque bias) and TeslaSLNag (fixed-point waveform), plus the
 * guarantee that only the forwarded Bus 0 -> Bus 2 copy of 0x370 is ever modified.
 */
#include "test_helpers.h"

/* Build a Bus 0 (party) 0x370 with an explicit 12-bit torsion-torque raw + hands_on_level. */
static FsdCanPacket make_0x370_raw(uint16_t torque_raw, uint8_t hands_on_level, uint8_t cnt, uint32_t ts_us) {
  FsdCanPacket p = {0};
  p.addr = FSD_CAN_ID_EPAS_SYS_STATUS;
  p.bus = FSD_BUS_PARTY;
  p.len = 8U;
  p.ts_us = ts_us;
  p.data[2] = (uint8_t)((torque_raw >> 8U) & 0x0FU);
  p.data[3] = (uint8_t)(torque_raw & 0xFFU);
  p.data[4] = (uint8_t)((hands_on_level & 0x03U) << 6U);
  p.data[6] = (uint8_t)(cnt & 0x0FU);
  p.data[7] = fsd_tesla_compute_checksum(&p);
  return p;
}

static uint16_t torque_raw_of(const FsdCanPacket *p) {
  return (uint16_t)(((uint16_t)(p->data[2] & 0x0FU) << 8U) | p->data[3]);
}

/* -------------------------------------------------------------------- TeslaKillNag */

static void test_kill_triggers_and_bounds(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 2U, 1000U); /* hands required = NOT_DETECTED */

  /* Level 2: 1.01-1.23 Nm (+-0.02) -> raw 2149..2175 */
  for (int i = 0; i < 200; i++) {
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, 1000U + (uint32_t)i * 10U);
    ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p));
    const uint16_t raw = torque_raw_of(&p);
    ASSERT_TRUE(raw >= 2149U && raw <= 2175U);
    ASSERT_EQ((p.data[4] >> 6U) & 0x03U, 1U);               /* handsOnLevel forced to 1 */
    ASSERT_TRUE(fsd_tesla_verify_checksum(&p));             /* resealed */
  }

  /* Level 3 and 4: 2.26-2.30 Nm -> raw 2276..2280 */
  const uint8_t reqs34[2] = {3U, 4U};
  for (int k = 0; k < 2; k++) {
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_NOMINAL, reqs34[k], 2000U);
    for (int i = 0; i < 100; i++) {
      FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, 2000U + (uint32_t)i * 10U);
      ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p));
      const uint16_t raw = torque_raw_of(&p);
      ASSERT_TRUE(raw >= 2276U && raw <= 2280U);
    }
  }
}

static void test_kill_inactive_requests(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  const uint8_t inactive[4] = {0U, 1U, 5U, 9U};
  for (int k = 0; k < 4; k++) {
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, inactive[k], 1000U);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, 3U, 1000U);
    const FsdCanPacket before = p;
    ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p));
    ASSERT_EQ(memcmp(&before, &p, sizeof(p)), 0); /* untouched */
  }
}

static void test_kill_counter_increments(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, 1000U);
  FsdCanPacket p = make_0x370_raw(2050U, 0U, 7U, 1000U);
  ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p));
  ASSERT_EQ(p.data[6] & 0x0FU, 8U); /* counter 7 -> 8 */
}

static void test_kill_real_hands_passthrough(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 2U, 1000U);
  /* real handsOnLevel != 0 means the driver's hands are detected: never inject */
  FsdCanPacket p = make_0x370_raw(2050U, 2U, 3U, 1000U);
  const FsdCanPacket before = p;
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p));
  ASSERT_EQ(memcmp(&before, &p, sizeof(p)), 0);
}

static void test_kill_hw4_2hz_freshness(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  /* 0x39B is only 2 Hz on HW4: stays fresh up to 1.5 s */
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, 1000000U);
  FsdCanPacket fresh = make_0x370_raw(2050U, 0U, 1U, 1000000U + 1400000U); /* +1.4 s */
  ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &fresh));

  FsdCanPacket stale = make_0x370_raw(2050U, 0U, 1U, 1000000U + 1600000U); /* +1.6 s */
  const FsdCanPacket before = stale;
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &stale));
  ASSERT_EQ(memcmp(&before, &stale, sizeof(stale)), 0);
}

static void test_off_mode_never_touches(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, 1000U);
  FsdCanPacket p = make_0x370_raw(2050U, 0U, 3U, 1000U);
  const FsdCanPacket before = p;
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_OFF, &p));
  ASSERT_EQ(memcmp(&before, &p, sizeof(p)), 0);
}

/* -------------------------------------------------------------------- helpers */

static uint16_t moving_speed_raw(void) { return 600U; }   /* kph_x100 = 800 >= 64 */
static uint16_t stopped_speed_raw(void) { return 500U; }  /* kph_x100 = 0 <= 16 */

/* -------------------------------------------------------------------- TeslaSLNag */

static void test_sl_smoothstep_and_carrier(void) {
  ASSERT_EQ(fsd_nag_smoothstep_q15(0U), 0U);
  ASSERT_EQ(fsd_nag_smoothstep_q15(FSD_SL_Q15), FSD_SL_Q15);
  ASSERT_EQ(fsd_nag_smoothstep_q15(FSD_SL_Q15 / 2U), FSD_SL_Q15 / 2U); /* symmetric midpoint */

  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  st.carrier_rng_state = 0x12345678U;
  ASSERT_EQ(fsd_nag_carrier(&st, 2050U), 2050U);  /* deadband passthrough */
  ASSERT_EQ(fsd_nag_carrier(&st, 2053U), 2053U);  /* |3| <= 5 */
  const uint16_t c = fsd_nag_carrier(&st, 2150U); /* stock +100 -> opposite sign, extra magnitude */
  ASSERT_TRUE(c < 2050U);
  ASSERT_TRUE((2050U - c) >= 110U && (2050U - c) <= 160U);
}

static void test_sl_motion_confirm_and_phases(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);

  uint32_t ts = 1000U;
  const uint32_t dt = 10000U; /* 100 Hz */
  bool saw_wait = false, saw_ramp_in = false, saw_interact = false, saw_ramp_out = false, saw_refr = false;
  int injected_before_confirm = 0;

  for (int i = 0; i < 1500; i++) {
    if ((i % 40) == 0) {
      fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts); /* 2 Hz-ish refresh, always fresh */
    }
    fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, ts);
    const bool mod = fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p);
    if (i < 29 && mod) {
      injected_before_confirm++; /* < 300 ms: still confirming motion, no inject */
    }
    switch (st.sl_phase) {
      case FSD_SL_WAIT: saw_wait = true; break;
      case FSD_SL_RAMP_IN: saw_ramp_in = true; break;
      case FSD_SL_INTERACT: saw_interact = true; break;
      case FSD_SL_RAMP_OUT: saw_ramp_out = true; break;
      case FSD_SL_REFRACTORY: saw_refr = true; break;
      default: break;
    }
    if (mod) {
      ASSERT_TRUE(fsd_tesla_verify_checksum(&p));
      ASSERT_EQ((p.data[4] >> 6U) & 0x03U, 1U);
      ASSERT_TRUE(torque_raw_of(&p) <= (uint16_t)FSD_NAG_RAW_MAX);
    }
    ts += dt;
  }
  ASSERT_EQ(injected_before_confirm, 0);
  ASSERT_TRUE(saw_wait && saw_ramp_in && saw_interact && saw_ramp_out && saw_refr);
}

static void test_sl_stop_and_stale_pause(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  uint32_t ts = 1000U;
  const uint32_t dt = 10000U;

  /* Confirm motion first */
  for (int i = 0; i < 60; i++) {
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
    fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, ts);
    (void)fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p);
    ts += dt;
  }
  ASSERT_TRUE(st.sl_phase != FSD_SL_PAUSED);

  /* Stop: speed <= 0.16 kph pauses immediately (no injection) */
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
  fsd_tesla_nag_on_speed(&st, stopped_speed_raw(), ts);
  FsdCanPacket p1 = make_0x370_raw(2050U, 0U, 1U, ts);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p1));
  ASSERT_EQ(st.sl_phase, FSD_SL_PAUSED);
  ts += dt;

  /* Re-confirm, then stale speed also pauses */
  for (int i = 0; i < 60; i++) {
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
    fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, ts);
    (void)fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p);
    ts += dt;
  }
  /* Speed last seen > 1.0 s ago -> stale -> pause. Advance ts without a fresh on_speed. */
  const uint32_t stale_ts = ts + 1100000U;
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, stale_ts);
  FsdCanPacket p2 = make_0x370_raw(2050U, 0U, 2U, stale_ts);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p2));
  ASSERT_EQ(st.sl_phase, FSD_SL_PAUSED);
}

static void test_sl_real_hands_resets(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  uint32_t ts = 1000U;
  const uint32_t dt = 10000U;
  for (int i = 0; i < 120; i++) {
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
    fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, ts);
    (void)fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p);
    ts += dt;
  }
  /* Driver grabs the wheel: real handsOnLevel != 0 -> passthrough and SL runtime cleared */
  FsdCanPacket grab = make_0x370_raw(2050U, 1U, 5U, ts);
  const FsdCanPacket before = grab;
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &grab));
  ASSERT_EQ(memcmp(&before, &grab, sizeof(grab)), 0);
  ASSERT_EQ(st.sl_phase, FSD_SL_IDLE);
  ASSERT_EQ(st.sl_move_ms, 0U);
}

static void test_sl_u32_micros_wrap_stability(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  /* Start just before the 32-bit microsecond wrap and cross it; now_ms must keep advancing. */
  uint32_t ts = 0xFFFFFF00U;
  const uint32_t dt = 10000U;
  uint32_t prev_ms = 0U;
  bool crossed = false;
  for (int i = 0; i < 400; i++) {
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
    fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, ts);
    (void)fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p);
    ASSERT_TRUE(st.now_ms >= prev_ms); /* monotonic, no backward jump at wrap */
    prev_ms = st.now_ms;
    if (ts + dt < ts) {
      crossed = true;
    }
    ts += dt;
  }
  ASSERT_TRUE(crossed);
  ASSERT_TRUE(st.now_ms >= 3000U); /* ~4 s of accumulated time */
}

/* Coop steering must never see the synthetic nag torque: on_rx consumes the real frame first. */
static void test_nag_does_not_disturb_last_epas(void) {
  FsdHybridConfig cfg = fsd_config_default_m3();
  cfg.enabled = 1U;
  cfg.nag_mode = FSD_NAG_MODE_KILL;
  fsd_config_seal(&cfg);
  ASSERT_TRUE(fsd_config_validate(&cfg));

  FsdHybridContext ctx;
  fsd_hybrid_init(&ctx, &cfg);
  fsd_tesla_nag_on_das(&ctx.nag, FSD_AP_ACTIVE_FSD, 3U, 1000U);

  /* Real 0x370 reports zero driver torque. process_rx_and_fwd runs on_rx (real) then transforms. */
  FsdCanPacket p = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, 0U, false, true, 0U, 1000U);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p);
  ASSERT_NEAR(ctx.last_epas.torque_nm, 0.0f, 0.001f); /* real torque, not the injected bias */
}

int main(void) {
  test_kill_triggers_and_bounds();
  test_kill_inactive_requests();
  test_kill_counter_increments();
  test_kill_real_hands_passthrough();
  test_kill_hw4_2hz_freshness();
  test_off_mode_never_touches();
  test_sl_smoothstep_and_carrier();
  test_sl_motion_confirm_and_phases();
  test_sl_stop_and_stale_pause();
  test_sl_real_hands_resets();
  test_sl_u32_micros_wrap_stability();
  test_nag_does_not_disturb_last_epas();
  printf("test_tesla_nag: all passed\n");
  return 0;
}
