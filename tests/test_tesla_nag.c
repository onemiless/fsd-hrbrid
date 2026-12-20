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

static void test_counter_continuity_on_transitions(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  /* Transition: inactive (cnt 5) -> KillNag active (cnt 6, 7) -> inactive (cnt 8) */
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 1U, 1000U);
  FsdCanPacket p5 = make_0x370_raw(2050U, 0U, 5U, 1000U);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p5));
  ASSERT_EQ(p5.data[6] & 0x0FU, 5U);

  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, 10000U);
  FsdCanPacket p6 = make_0x370_raw(2050U, 0U, 6U, 10000U);
  ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p6));
  ASSERT_EQ(p6.data[6] & 0x0FU, 6U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&p6));

  FsdCanPacket p7 = make_0x370_raw(2050U, 0U, 7U, 20000U);
  ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p7));
  ASSERT_EQ(p7.data[6] & 0x0FU, 7U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&p7));

  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 1U, 30000U);
  FsdCanPacket p8 = make_0x370_raw(2050U, 0U, 8U, 30000U);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p8));
  ASSERT_EQ(p8.data[6] & 0x0FU, 8U);
}

static void test_kill_rerandomizes_after_leaving_level2(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 2U, 1000U);
  FsdCanPacket p1 = make_0x370_raw(2050U, 0U, 1U, 1000U);
  ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p1));
  const uint16_t first_base = st.kill_level2_base_raw;
  ASSERT_EQ(st.kill_prev_hands_on_req, 2U);

  /* Leaving req==2 to req==1 must clear kill_prev_hands_on_req so next req==2 picks a fresh base */
  bool changed = false;
  for (int trial = 0; trial < 20; trial++) {
    const uint32_t ts = 20000U + (uint32_t)trial * 20000U;
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 1U, ts);
    FsdCanPacket pi = make_0x370_raw(2050U, 0U, (uint8_t)trial, ts);
    ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &pi));
    ASSERT_EQ(st.kill_prev_hands_on_req, 0U);

    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 2U, ts + 10000U);
    FsdCanPacket pa = make_0x370_raw(2050U, 0U, (uint8_t)(trial + 1), ts + 10000U);
    ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &pa));
    if (st.kill_level2_base_raw != first_base) {
      changed = true;
    }
  }
  ASSERT_TRUE(changed);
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
  ASSERT_EQ(fsd_nag_lerp_raw(2050, 1950, FSD_SL_Q15 / 2U), 2000);
  ASSERT_EQ(fsd_nag_lerp_raw(2050, 2049, FSD_SL_Q15 / 2U), 2049); /* negative half rounds away from 0 */
  ASSERT_EQ(fsd_nag_lerp_raw(2050, 2051, FSD_SL_Q15 / 2U), 2051); /* positive half rounds away from 0 */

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
    if (i < 30 && mod) {
      injected_before_confirm++; /* < 300 ms (0..290 ms): still confirming motion, no inject */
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

/* Idle gap and intermediate speeds must never bypass the contiguous 300 ms motion confirmation. */
static void test_sl_idle_gap_and_intermediate_speed_reset(void) {
  FsdTeslaNagState st;
  fsd_tesla_nag_reset(&st);
  const uint32_t dt = 10000U;
  uint32_t ts = 1000U;

  /* Run 200 ms of moving speed, then drop to intermediate 0.40 kph (raw=505 -> kph_x100=40) */
  for (int i = 0; i < 20; i++) {
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
    fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, ts);
    ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p));
    ts += dt;
  }
  ASSERT_TRUE(st.sl_move_ms > 0U && st.sl_move_ms < FSD_SL_MOVE_CONFIRM_MS);
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
  fsd_tesla_nag_on_speed(&st, 505U, ts); /* 0.40 kph: between stop (0.16) and move (0.64) */
  FsdCanPacket p_mid = make_0x370_raw(2050U, 0U, 1U, ts);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p_mid));
  ASSERT_EQ(st.sl_move_ms, 0U);
  ts += dt;

  /* Confirm motion normally, then trigger an AP-off / hands-on idle gap of 5 seconds */
  for (int i = 0; i < 40; i++) {
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
    fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, ts);
    (void)fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p);
    ts += dt;
  }
  ASSERT_TRUE(st.sl_moving_confirmed);
  fsd_tesla_nag_on_das(&st, FSD_AP_AVAILABLE, 0U, ts);
  FsdCanPacket p_off = make_0x370_raw(2050U, 0U, 2U, ts);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p_off));

  /* 5 s later, AP re-engages while moving: first frame must NOT immediately inject */
  ts += 5000000U;
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
  fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
  FsdCanPacket p_re = make_0x370_raw(2050U, 0U, 3U, ts);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p_re));
  ASSERT_EQ(st.sl_move_ms, 0U);
  ASSERT_TRUE(!st.sl_moving_confirmed);

  /* EPAS 0x370 reception gap (500 ms) with NO intervening clear while DAS & speed stay fresh:
   * must NOT count the gap toward motion confirmation or inject on the returning frame. */
  for (int i = 0; i < 10; i++) {
    ts += dt;
    fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
    fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
    FsdCanPacket p = make_0x370_raw(2050U, 0U, (uint8_t)i, ts);
    ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p));
  }
  ASSERT_TRUE(st.sl_move_ms >= 90U && st.sl_move_ms < FSD_SL_MOVE_CONFIRM_MS);
  ts += 500000U; /* 500 ms EPAS blackout; DAS and speed arrive fresh right before 0x370 returns */
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
  fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
  FsdCanPacket p_gap = make_0x370_raw(2050U, 0U, 4U, ts);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p_gap));
  ASSERT_EQ(st.sl_move_ms, 0U);
  ASSERT_TRUE(!st.sl_moving_confirmed);
}

/* Correction phase ramps smoothly (no step jump at 65%) and ALL boundaries (incl. RAMP_OUT -> REFRACTORY
 * with non-deadband source_raw) stay continuous. */
static void test_sl_smooth_correction_and_continuity(void) {
  const uint16_t sources[2] = {2050U, 2150U}; /* deadband and non-deadband */
  for (int sc = 0; sc < 2; sc++) {
    FsdTeslaNagState st;
    fsd_tesla_nag_reset(&st);
    st.event_rng_state = 0x13579BDFU;
    st.carrier_rng_state = 0x2468ACE1U;

    uint32_t ts = 1000U;
    const uint32_t dt = 10000U;
    uint16_t prev_raw = sources[sc];
    bool have_prev = false;
    uint8_t prev_phase = FSD_SL_IDLE;
    bool expect_first_refr = false;
    bool saw_corr_ramp = false;
    bool saw_first_refr = false;
    bool saw_refr_walk = false;
    int max_step_all_injected = 0;

    for (int i = 0; i < 6000; i++) {
      if ((i % 40) == 0) {
        fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, ts);
      }
      fsd_tesla_nag_on_speed(&st, moving_speed_raw(), ts);
      FsdCanPacket p = make_0x370_raw(sources[sc], 0U, (uint8_t)i, ts);
      const bool mod = fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p);
      if (mod) {
        const uint16_t cur = torque_raw_of(&p);
        if (have_prev) {
          const int diff = (cur > prev_raw) ? (int)(cur - prev_raw) : (int)(prev_raw - cur);
          if (diff > max_step_all_injected) {
            max_step_all_injected = diff;
          }
          if ((prev_phase == FSD_SL_INTERACT) && st.sl_do_corr && (cur != (uint16_t)st.sl_peak_raw) &&
              (cur != (uint16_t)st.sl_corr_raw)) {
            saw_corr_ramp = true;
          }
          if (expect_first_refr) {
            /* First REFRACTORY frame after final RAMP_OUT frame: exact handoff (constant source_raw). */
            ASSERT_EQ(diff, 0);
            saw_first_refr = true;
            expect_first_refr = false;
          } else if (prev_phase == FSD_SL_REFRACTORY) {
            ASSERT_TRUE(diff <= FSD_SL_CARRIER_STEP_MAX);
            saw_refr_walk = true;
          }
          if ((prev_phase == FSD_SL_RAMP_OUT) && (st.sl_phase == FSD_SL_REFRACTORY)) {
            expect_first_refr = true;
          }
        }
        prev_raw = cur;
        prev_phase = st.sl_phase;
        have_prev = true;
      }
      ts += dt;
    }
    ASSERT_TRUE(saw_corr_ramp);
    ASSERT_TRUE(saw_first_refr);
    ASSERT_TRUE(saw_refr_walk);
    /* Every consecutive injected frame across WAIT/RAMP_IN/INTERACT/RAMP_OUT/REFRACTORY is smooth */
    ASSERT_TRUE(max_step_all_injected < 25);
  }
}

/* Armed FSM: on_rx consumes real 0x370 untouched; valid frames rewrite Bus 0->2 copy; invalid QF never rewrites. */
static void test_nag_armed_isolation_and_rx_validity(void) {
  FsdHybridConfig cfg = fsd_config_default_m3();
  cfg.enabled = 1U;
  cfg.nag_mode = FSD_NAG_MODE_KILL;
  fsd_config_seal(&cfg);
  ASSERT_TRUE(fsd_config_validate(&cfg));

  FsdHybridContext ctx;
  fsd_hybrid_init(&ctx, &cfg);
  TestBusSim sim = {0};
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 15.0f);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);

  /* Drive DAS_status = ACTIVE_FSD, hands_on_state = 3 (VISUAL) */
  sim.now_us += 20000U;
  FsdCanPacket das = make_0x39b(FSD_AP_ACTIVE_FSD, 0U, 3U, 0U, 0U, 80U, (uint8_t)(sim.cnt_39b++ & 0x0FU), sim.now_us);
  ASSERT_EQ(fsd_hybrid_process_rx_and_fwd(&ctx, &das), (int)FSD_BUS_PARTY);
  sim.now_us += 10000U;

  /* Valid real 0x370 (zero torque, hands=0, sas_qf=true): forwarded Bus 0->2 copy is rewritten, last_epas stays real */
  const uint8_t c1 = (uint8_t)(sim.cnt_370++ & 0x0FU);
  FsdCanPacket p = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, 0U, false, true, c1, sim.now_us);
  const int dest = fsd_hybrid_process_rx_and_fwd(&ctx, &p);
  ASSERT_EQ(dest, (int)FSD_BUS_AP_PARTY);
  ASSERT_NEAR(ctx.last_epas.torque_nm, 0.0f, 0.001f);
  ASSERT_EQ(ctx.last_epas.hands_on_level, 0U);
  ASSERT_EQ((p.data[4] >> 6U) & 0x03U, 1U);        /* forwarded copy carries HO1 */
  ASSERT_TRUE(torque_raw_of(&p) >= 2276U && torque_raw_of(&p) <= 2280U);
  ASSERT_EQ(p.data[6] & 0x0FU, c1);                 /* OEM rolling counter preserved */
  ASSERT_TRUE(fsd_tesla_verify_checksum(&p));

  /* Invalid-QF 0x370 (sas_qf_valid=false): fails RX validation and MUST NOT be rewritten */
  sim.now_us += 10000U;
  const uint8_t c2 = (uint8_t)(sim.cnt_370++ & 0x0FU);
  FsdCanPacket bad_qf = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, 0U, false, false, c2, sim.now_us);
  const FsdCanPacket before = bad_qf;
  ASSERT_EQ(fsd_hybrid_process_rx_and_fwd(&ctx, &bad_qf), (int)FSD_BUS_AP_PARTY);
  ASSERT_EQ(memcmp(&before, &bad_qf, sizeof(bad_qf)), 0);
}

static void test_mode_switch_release(void) {
  for (uint8_t mode = FSD_NAG_MODE_OFF; mode <= FSD_NAG_MODE_KILL; mode++) {
    for (uint8_t phase = FSD_SL_WAIT; phase <= FSD_SL_REFRACTORY; phase++) {
      FsdTeslaNagState st = {0};
      const uint32_t start = UINT32_MAX - 100000U;
      fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, start);
      fsd_tesla_nag_on_speed(&st, 900U, start);
      fsd_tesla_nag_on_mode_change(&st, FSD_NAG_MODE_OFF, FSD_NAG_MODE_SL);
      ASSERT_TRUE(st.das_seen && st.speed_seen);
      st.sl_phase = phase;
      st.sl_moving_confirmed = true;
      st.sl_output_raw = 1930U;
      fsd_nag_tick_time(&st, start);
      fsd_tesla_nag_on_mode_change(&st, FSD_NAG_MODE_SL, mode);
      uint16_t last = 1930U;
      for (uint32_t ms = 0U; ms <= 320U; ms += 10U) {
        const uint16_t source = (uint16_t)(2050U + ms / 10U);
        FsdCanPacket p = make_0x370_raw(source, 0U, 7U, start + ms * 1000U);
        const FsdCanPacket before = p;
        ASSERT_EQ(fsd_tesla_nag_transform_0x370(&st, mode, &p), ms < 320U);
        const uint16_t raw = torque_raw_of(&p);
        ASSERT_TRUE((raw >= last) && (raw <= last + 8U));
        if (ms == 0U) { ASSERT_EQ(raw, last); }
        if (ms == 160U) { ASSERT_EQ(raw, 1998U); }
        if (ms == 320U) { ASSERT_EQ(memcmp(&before, &p, sizeof(p)), 0); }
        ASSERT_EQ(p.data[6], 7U);
        ASSERT_TRUE(fsd_tesla_verify_checksum(&p));
        last = raw;
      }
      ASSERT_EQ(st.sl_phase, FSD_SL_IDLE);
      FsdCanPacket next = make_0x370_raw(2050U, 0U, 8U, start + 330000U);
      ASSERT_EQ(fsd_tesla_nag_transform_0x370(&st, mode, &next), mode == FSD_NAG_MODE_KILL);
    }
  }
}

static void test_mode_switch_idle_and_guard(void) {
  FsdTeslaNagState st = {0};
  fsd_tesla_nag_on_das(&st, FSD_AP_ACTIVE_FSD, 3U, 0U);
  fsd_tesla_nag_on_speed(&st, 900U, 0U);
  fsd_tesla_nag_on_mode_change(&st, FSD_NAG_MODE_OFF, FSD_NAG_MODE_KILL);
  FsdCanPacket p = make_0x370_raw(2050U, 0U, 1U, 10000U);
  ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p));
  fsd_tesla_nag_on_mode_change(&st, FSD_NAG_MODE_KILL, FSD_NAG_MODE_SL);
  p = make_0x370_raw(2070U, 0U, 2U, 20000U);
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p));
  ASSERT_EQ(st.sl_phase, FSD_SL_PAUSED);
  fsd_tesla_nag_on_mode_change(&st, FSD_NAG_MODE_SL, FSD_NAG_MODE_KILL);
  ASSERT_TRUE(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p));
  fsd_tesla_nag_on_mode_change(&st, FSD_NAG_MODE_KILL, FSD_NAG_MODE_SL);
  for (uint32_t i = 0U; i <= 30U; i++) {
    p = make_0x370_raw(2070U, 0U, 3U, 30000U + 10000U * i);
    ASSERT_EQ(fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_SL, &p), i == 30U);
  }
  fsd_tesla_nag_on_mode_change(&st, FSD_NAG_MODE_SL, FSD_NAG_MODE_OFF);
  ASSERT_EQ(st.sl_phase, FSD_SL_RELEASE);
  fsd_tesla_nag_on_mode_change(&st, FSD_NAG_MODE_OFF, FSD_NAG_MODE_KILL);
  ASSERT_EQ(st.sl_phase, FSD_SL_RELEASE);
  p = make_0x370_raw(2070U, 1U, 4U, 340000U);
  const FsdCanPacket before = p;
  ASSERT_TRUE(!fsd_tesla_nag_transform_0x370(&st, FSD_NAG_MODE_KILL, &p));
  ASSERT_EQ(memcmp(&before, &p, sizeof(p)), 0);
  ASSERT_EQ(st.sl_phase, FSD_SL_IDLE);
}

int main(void) {
  test_mode_switch_release();
  test_mode_switch_idle_and_guard();
  test_kill_triggers_and_bounds();
  test_kill_inactive_requests();
  test_counter_continuity_on_transitions();
  test_kill_rerandomizes_after_leaving_level2();
  test_kill_real_hands_passthrough();
  test_kill_hw4_2hz_freshness();
  test_off_mode_never_touches();
  test_sl_smoothstep_and_carrier();
  test_sl_motion_confirm_and_phases();
  test_sl_stop_and_stale_pause();
  test_sl_real_hands_resets();
  test_sl_u32_micros_wrap_stability();
  test_sl_idle_gap_and_intermediate_speed_reset();
  test_sl_smooth_correction_and_continuity();
  test_nag_armed_isolation_and_rx_validity();
  printf("test_tesla_nag: all passed\n");
  return 0;
}
