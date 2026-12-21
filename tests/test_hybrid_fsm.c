#include "tests/test_helpers.h"

static void test_deferred_relay_intercept_while_oem_active(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);

  /* OEM FSD is already active during boot -> Panda must stay in ARMING_WAIT (relay closed) */
  for (int i = 0; i < 60; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
    if ((i % 5) == 0) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    }
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_TRUE(!fsd_hybrid_want_relay_intercept(&ctx));

  /* Once OEM becomes idle, arming completes into PASSTHROUGH */
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                         FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_NONE, true, NULL, NULL);
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(fsd_hybrid_want_relay_intercept(&ctx));
}

static void test_m2_passthrough_mode_never_modifies_0x488(void) {
  const FsdHybridConfig cfg = fsd_config_default_passthrough();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 22.0f);

  FsdCanPacket out = {0};
  int dest = -1;
  /* Even with active HW4 FSD and 1.5 Nm driver torque, enabled=0 keeps 0x488 bit-exact */
  for (int i = 0; i < 20; i++) {
    const uint8_t cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket expected = make_0x488(3.0f, FSD_STEER_CTRL_FSD, true, 0U, cnt, sim.now_us + 20000U);
    sim_feed_healthy_cycle(&ctx, &sim, 22.0f, 3.0f, 1.5f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 3.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
  }
}

static void test_hw4_fsd_coop_active_return_and_hard_exits(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);

  FsdCanPacket out = {0};
  int dest = -1;

  /* 1. Zero torque under active HW4 FSD -> bit-exact passthrough */
  {
    const uint8_t cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket expected = make_0x488(2.0f, FSD_STEER_CTRL_FSD, true, 0U, cnt, sim.now_us + 20000U);
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 0.2f, 0U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
  }

  /* 2. Driver applies 1.8 Nm left -> COOP_ACTIVE modifies 0x488 smoothly while preserving ctrl_type=4 & counter */
  FsdSteeringControlMsg sc = {0};
  for (int i = 0; i < 30; i++) {
    const uint8_t cnt = sim.cnt_488 & 0x0FU;
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    ASSERT_TRUE(fsd_tesla_verify_checksum(&out));
    ASSERT_TRUE(fsd_decode_steering_control(&out, FSD_STEER_PROTO_THREE_BIT, &sc));
    ASSERT_EQ(sc.logical_ctrl_type, FSD_STEER_CTRL_FSD);
    ASSERT_EQ(sc.counter, cnt);
  }
  ASSERT_TRUE(sc.angle_deg > 3.5f);
  ASSERT_TRUE(ctx.coop.angle_override_deg <= 5.01f);

  /* 3. Driver releases wheel -> COOP_RETURNING smoothly decays back to PASSTHROUGH */
  bool saw_returning = false;
  for (int i = 0; i < 120; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 0.1f, 0U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_TRUE(fsd_tesla_verify_checksum(&out));
    if (ctx.state == HYBRID_STATE_COOP_RETURNING) {
      saw_returning = true;
    }
    if (ctx.state == HYBRID_STATE_PASSTHROUGH) {
      break;
    }
  }
  ASSERT_TRUE(saw_returning);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_NEAR(ctx.coop.angle_override_deg, 0.0f, 0.001f);

  /* 4. Hard driver pull (>= 4.5 Nm) -> immediately yields unmodified OEM frame */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.6f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  {
    const uint8_t cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket expected = make_0x488(2.0f, FSD_STEER_CTRL_FSD, true, 0U, cnt, sim.now_us + 20000U);
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 4.6f, 3U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
    ASSERT_TRUE(ctx.disengage_reentry_latch);
  }
  /* Re-entry latch: holding 1.6 Nm after a hard pull never re-engages until released */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.6f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 0.1f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_TRUE(!ctx.disengage_reentry_latch);

  /* 5. AEB active -> immediate unmodified passthrough */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.6f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  {
    const uint8_t cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket expected = make_0x488(2.0f, FSD_STEER_CTRL_FSD, true, 0U, cnt, sim.now_us + 20000U);
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.6f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 1U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
  }

  /* 6. OEM Emergency Lane Keep (ctrl_type=3) & Autopark (acc_state=6) -> never modified */
  {
    const uint8_t cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket expected = make_0x488(2.0f, FSD_STEER_CTRL_EMERGENCY_LANE_KEEP, true, 0U, cnt, sim.now_us + 20000U);
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.6f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_EMERGENCY_LANE_KEEP, true, &out, &dest);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
  }
  sim_ramp_speed(&ctx, &sim, 25.0f, 2.0f);
  {
    const uint8_t cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket expected = make_0x488(2.0f, FSD_STEER_CTRL_FSD, true, 0U, cnt, sim.now_us + 20000U);
    sim_feed_healthy_cycle(&ctx, &sim, 2.0f, 2.0f, 1.6f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 6U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
  }
}

static void test_intervention_timeout_ramps_smoothly_and_latches(void) {
  FsdHybridConfig cfg = fsd_config_default_m3();
  cfg.max_intervention_ms = 1000U; /* 1 s for fast test */
  fsd_config_seal(&cfg);

  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);

  FsdCanPacket out = {0};
  int dest = -1;
  bool saw_forced_return = false;

  /* Hold 1.5 Nm continuously for 3 seconds -> must ramp smoothly to 0 after 1 s and NOT re-enter while held */
  for (int i = 0; i < 150; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.5f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    if ((i % 5) == 0) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    }
    if (ctx.force_return_latch && (ctx.state == HYBRID_STATE_COOP_RETURNING)) {
      saw_forced_return = true;
    }
  }
  ASSERT_TRUE(saw_forced_return);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(ctx.force_return_latch);

  /* Releasing torque clears latch and allows a fresh intervention */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 0.1f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_TRUE(!ctx.force_return_latch);
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.5f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
}

static void test_ten_second_window_includes_brief_releases(void) {
  FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  sim.now_us = UINT32_MAX - 5000000U;
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 2.0f);
  for (int i = 0; i <= 500; i++) {
    const float torque = ((i == 250) || (i == 499)) ? 0.0f : 1.5f;
    sim_feed_healthy_cycle(&ctx, &sim, 2.0f, 0.0f, torque, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
    if ((i % 5) == 0) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    }
    ASSERT_EQ(ctx.force_return_latch, i == 500);
    if (i == 498) { ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE); }
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);
  cfg.max_intervention_ms = 10001U;
  fsd_config_seal(&cfg);
  ASSERT_TRUE(!fsd_config_validate(&cfg));
}

static void test_high_g_oem_curve_passes_unmodified_without_fault(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);

  FsdCanPacket out = {0};
  int dest = -1;
  /* At 90 km/h (25 m/s), Model Y ISO max angle is 16.52 deg; OEM commanding 20 deg passes straight through */
  const uint8_t cnt = sim.cnt_488 & 0x0FU;
  const FsdCanPacket expected = make_0x488(20.0f, FSD_STEER_CTRL_FSD, true, 0U, cnt, sim.now_us + 20000U);
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 20.0f, 1.5f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 20.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(dest, FSD_BUS_PARTY);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
  ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
}


static FsdSteerEventV1 last_steer_event(FsdHybridContext *ctx) {
  FsdSteerEventV1 evt = {0};
  FsdSteerEventV1 tmp = {0};
  while (fsd_steer_ring_pop(&ctx->steer_ring, &tmp)) {
    ASSERT_TRUE(fsd_steer_evt_verify(&tmp));
    evt = tmp;
  }
  return evt;
}

static void test_unknown_proto_never_modifies(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  ASSERT_EQ(ctx.steer_proto, FSD_STEER_PROTO_UNKNOWN);

  /* No 0x489/0x054 marker: arm, then OEM FSD (3-bit 4) and ELK (3) with driver torque */
  sim.suppress_3bit_marker = true;
  for (int i = 0; i < 40; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                           FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
    if ((i % 5) == 0) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    }
  }
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.steer_proto, FSD_STEER_PROTO_UNKNOWN);

  const uint8_t raw_types[2] = {FSD_STEER_CTRL_FSD, FSD_STEER_CTRL_EMERGENCY_LANE_KEEP};
  for (int k = 0; k < 2; k++) {
    for (int i = 0; i < 10; i++) {
      FsdCanPacket out = {0};
      int dest = -1;
      const uint8_t cnt = sim.cnt_488 & 0x0FU;
      const FsdCanPacket expected = make_0x488(2.0f, raw_types[k], true, 0U, cnt, sim.now_us + 20000U);
      sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                             FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, raw_types[k], true, &out, &dest);
      ASSERT_EQ(dest, FSD_BUS_PARTY);
      ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
      ASSERT_TRUE(!ctx.last_0x488_modified);
      ASSERT_TRUE(ctx.last_steer_ctrl.logical_ctrl_type != FSD_STEER_CTRL_ANGLE_CONTROL);
      const FsdSteerEventV1 evt = last_steer_event(&ctx);
      ASSERT_EQ(evt.guard_reason, FSD_GUARD_PROTO_UNKNOWN);
      ASSERT_EQ(evt.modified, 0U);
    }
  }
}

static void test_first_frame_rate_reference_is_last_tx(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);

  FsdCanPacket out = {0};
  int dest = -1;
  /* OEM holds 0 deg below deadzone -> EPAS last received 0.0 */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 0.2f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(ctx.last_tx_angle_valid);
  ASSERT_EQ(ctx.last_tx_angle_01deg, 0);

  /* OEM jumps to 3 deg exactly as the driver crosses the deadzone */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 3.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  float max_a = 0.0f;
  float max_d = 0.0f;
  fsd_iso_angle_bounds_deg(25.0f, &max_a, &max_d);
  FsdSteeringControlMsg sc = {0};
  ASSERT_TRUE(fsd_decode_steering_control(&out, FSD_STEER_PROTO_THREE_BIT, &sc));
  /* First modified frame is rate-limited relative to the previous transmitted 0.0, not the new 3.0 */
  ASSERT_TRUE(fabsf(sc.angle_deg) <= (max_d + 0.1f));
  ASSERT_EQ(ctx.last_tx_angle_01deg, sc.angle_can_01deg * -1);
  const FsdSteerEventV1 evt = last_steer_event(&ctx);
  ASSERT_TRUE(fsd_steer_evt_verify(&evt));
  ASSERT_EQ(evt.steer_diag & 0x8032U, 0x8012U);
  ASSERT_EQ(evt.orig_angle_01deg, 30);
  ASSERT_EQ(evt.out_angle_01deg, ctx.last_tx_angle_01deg);
  ASSERT_EQ(evt.modified, 1U);
  ASSERT_EQ(evt.guard_reason, FSD_GUARD_NONE);
}

static void test_high_g_proactive_withdrawal(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);

  float max_a = 0.0f;
  float max_d = 0.0f;
  fsd_iso_angle_bounds_deg(24.0f, &max_a, &max_d);

  FsdCanPacket out = {0};
  int dest = -1;
  for (int i = 0; i < 20; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  ASSERT_TRUE(ctx.coop.angle_override_deg > 1.0f);

  /* OEM curve tightens to 88% of the ISO max: smooth withdrawal starts while still modifying */
  const float oem = 0.88f * max_a;
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, oem, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, oem, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);
  ASSERT_TRUE(ctx.force_return_latch);
  ASSERT_EQ(last_steer_event(&ctx).guard_reason, FSD_GUARD_HIGH_G_WITHDRAW);
  ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);

  /* Withdrawal completes without fault, then latch holds PASSTHROUGH while torque is held */
  for (int i = 0; i < 200 && ctx.state != HYBRID_STATE_PASSTHROUGH; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, oem, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, oem, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, oem, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, oem, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);
}

static void test_brake_disengage_reentry_latch(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);

  FsdCanPacket out = {0};
  int dest = -1;
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);

  /* Brake pressed -> immediate unmodified OEM, latch armed */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 2U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);
  ASSERT_TRUE(ctx.disengage_reentry_latch);
  ASSERT_EQ(last_steer_event(&ctx).guard_reason, FSD_GUARD_BRAKE);

  /* Brake released but torque still held -> no automatic re-entry */
  for (int i = 0; i < 10; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(last_steer_event(&ctx).guard_reason, FSD_GUARD_REENTRY_LATCH);
  }
  /* Release into deadzone clears latch; a fresh push re-engages */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 0.2f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_TRUE(!ctx.disengage_reentry_latch);
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
}

static void test_extended_frame_never_transformed(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  (void)last_steer_event(&ctx);

  FsdCanPacket ext = make_0x488(1.0f, FSD_STEER_CTRL_FSD, true, 0U, 3U, sim.now_us + 1000U);
  ext.extended = 1U;
  const FsdCanPacket before = ext;
  ASSERT_EQ(fsd_hybrid_fwd_transform(&ctx, &ext), FSD_BUS_PARTY);
  ASSERT_EQ(memcmp(ext.data, before.data, 8U), 0);
  FsdSteerEventV1 evt = {0};
  ASSERT_TRUE(!fsd_steer_ring_pop(&ctx.steer_ring, &evt));
}

static void test_transient_hard_pull_between_0x488_frames_latches(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);

  FsdCanPacket out = {0};
  int dest = -1;
  for (int i = 0; i < 5; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  ASSERT_TRUE(ctx.last_0x488_modified);

  /* Between two 50 Hz 0x488 frames: 100 Hz 0x370 spikes to 5.0 Nm, then drops to 1.8 Nm before 0x488 */
  FsdCanPacket p370_hard = make_0x370(0.0f, 5.0f, 3U, FSD_EAC_ACTIVE, 0U, false, true,
                                      sim.cnt_370++ & 0x0FU, sim.now_us + 10000U);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p370_hard);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(ctx.disengage_reentry_latch);

  /* Next 0x488 sees 1.8 Nm (still above deadzone): latch must hold PASSTHROUGH, never re-enter */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);
  ASSERT_EQ(last_steer_event(&ctx).guard_reason, FSD_GUARD_REENTRY_LATCH);

  /* Release into deadzone clears latch, then re-engage coop */
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_TRUE(!ctx.disengage_reentry_latch);
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);

  /* Transient hard pull followed by full release (0 Nm) before 0x488: must still report DRIVER_OVERRIDE */
  FsdCanPacket p370_hard2 = make_0x370(0.0f, 5.0f, 3U, FSD_EAC_ACTIVE, 0U, false, true,
                                       sim.cnt_370++ & 0x0FU, sim.now_us + 10000U);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p370_hard2);
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);
  ASSERT_EQ(last_steer_event(&ctx).guard_reason, FSD_GUARD_DRIVER_OVERRIDE);
}

static void test_return_completion_respects_exact_iso_integer_bound(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 30.0f);

  FsdCanPacket out = {0};
  int dest = -1;
  /* Build a meaningful override in COOP_ACTIVE, then release so we stay in COOP_RETURNING */
  for (int i = 0; i < 10; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 30.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  sim_feed_healthy_cycle(&ctx, &sim, 30.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);

  /*
   * At 30 m/s, max_delta_01deg = int(0.252 * 10) + 1 = 3 (0.3 deg).
   * Place last_tx at 0 (0.0 deg) with tiny remaining override, and feed an OEM frame at +0.4 deg (4 counts):
   * the clamped out_01deg is +2 or +3 (within 1 count of orig_01deg=4), but orig_01deg=4 violates max_delta_01deg=3!
   * Return completion must NOT substitute unmodified orig_01deg=4.
   */
  ctx.coop.angle_override_deg = 0.05f;
  ctx.last_tx_angle_01deg = 0;
  ctx.coop.out_angle_last_deg = 0.0f;
  const int32_t prev_tx = ctx.last_tx_angle_01deg;
  const uint32_t prev_ts = ctx.last_tx_ts_us;
  const float v_min = fsd_hybrid_v_min(&ctx);

  sim_feed_healthy_cycle(&ctx, &sim, 30.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.4f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(dest, FSD_BUS_PARTY);
  const int32_t tx_01deg = fsd_steering_phys_01deg(&out);
  ASSERT_TRUE(fsd_iso_verify_angle_01deg(tx_01deg, prev_tx, fsd_elapsed_us(out.ts_us, prev_ts), v_min));
  ASSERT_TRUE(tx_01deg < 4);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);
}

static void test_runtime_coop_withdrawal(void) {
  const FsdHybridConfig cfg = fsd_config_default_passthrough();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  ASSERT_EQ(fsd_hybrid_set_runtime_modes(&ctx, -2, 1, 0U), FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(fsd_hybrid_set_runtime_modes(&ctx, 2, 1, 0U), FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(fsd_hybrid_set_runtime_modes(&ctx, 1, -2, 0U), FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(fsd_hybrid_set_runtime_modes(&ctx, 1, 3, 0U), FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(memcmp(&cfg, &ctx.cfg, sizeof(cfg)), 0);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);
  ASSERT_EQ(fsd_hybrid_set_runtime_modes(&ctx, 1, -1, sim.now_us), FSD_HOST_OK);
  ASSERT_TRUE(fsd_config_validate(&ctx.cfg));
  FsdCanPacket out = {0};
  for (int i = 0; i < 30; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, NULL);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  const float offset = ctx.coop.angle_override_deg;
  ASSERT_TRUE(offset > 1.0f);
  ASSERT_EQ(fsd_hybrid_set_runtime_modes(&ctx, 0, -1, sim.now_us), FSD_HOST_OK);
  ASSERT_TRUE(ctx.force_return_latch && fsd_config_validate(&ctx.cfg));
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);
  ASSERT_NEAR(ctx.coop.angle_override_deg, offset, 0.001f);
  for (int i = 0; i < 120; i++) {
    const int32_t last = ctx.last_tx_angle_01deg;
    /* Release then reapply torque to clear the latch and exercise the disabled re-entry guard. */
    const float torque = (i == 1) ? 0.0f : 1.8f;
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, torque, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, &out, NULL);
    ASSERT_TRUE(fsd_iso_verify_angle_01deg(fsd_steering_phys_01deg(&out), last, 20000U, fsd_hybrid_v_min(&ctx)));
    ASSERT_TRUE(fsd_tesla_verify_checksum(&out));
    ASSERT_TRUE((ctx.state == HYBRID_STATE_COOP_RETURNING) || (ctx.state == HYBRID_STATE_PASSTHROUGH));
    if (i == 0) { ASSERT_TRUE(ctx.last_0x488_modified); }
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.last_tx_angle_01deg, 0);
  ASSERT_TRUE(!ctx.last_0x488_modified && (ctx.fault_mask == 0U));
}

/* Runtime test option: arm_while_ap_active lets ARMING_WAIT open the relay while OEM FSD is active */
static void test_arm_while_ap_active_policy(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  ASSERT_EQ(cfg.arm_while_ap_active, 0U);
  FsdHybridConfig bad = cfg;
  bad.arm_while_ap_active = 2U;
  fsd_config_seal(&bad);
  ASSERT_TRUE(!fsd_config_validate(&bad));
  bad = cfg;
  bad.nag_reserved[1] = 1U;
  fsd_config_seal(&bad);
  ASSERT_TRUE(!fsd_config_validate(&bad));

  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  ASSERT_EQ(fsd_hybrid_set_arm_policy(&ctx, 2U, 0U), FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(memcmp(&cfg, &ctx.cfg, sizeof(cfg)), 0);

  /* Default 0: OEM FSD active while driving keeps the relay closed */
  for (int i = 0; i < 100; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
    if ((i % 5) == 0) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    }
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_TRUE(ctx.ignition_drive);

  /* Selectable while driving (RAM only, resealed); arms within one arming window with FSD + driver torque active */
  ASSERT_EQ(fsd_hybrid_set_arm_policy(&ctx, 1U, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(ctx.cfg.arm_while_ap_active, 1U);
  ASSERT_TRUE(fsd_config_validate(&ctx.cfg));
  for (int i = 0; i < 35 && (ctx.state != HYBRID_STATE_PASSTHROUGH); i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.5f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
    if ((i % 5) == 4) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    }
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(fsd_hybrid_want_relay_intercept(&ctx));
  ASSERT_TRUE(fsd_is_ap_active_state(ctx.last_das_status.autopilot_state));
  ASSERT_TRUE(!ctx.intercept_settled);
  ASSERT_TRUE(!ctx.last_tx_angle_valid);

  /*
   * During the 100 ms post-split relay-settling window, active FSD + nonzero driver torque must
   * forward 0x488 strictly unmodified (NO_TX_REF) and keep last_tx_angle_valid false.
   */
  for (int i = 0; i < 4; i++) { /* +20, +40, +60, +80 ms: still settling */
    const uint8_t next_cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket expected = make_0x488(1.0f, FSD_STEER_CTRL_FSD, true, 0U, next_cnt, sim.now_us + 20000U);
    FsdCanPacket out = {0};
    int dest = -1;
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.5f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
    ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_TRUE(!ctx.intercept_settled);
    ASSERT_TRUE(!ctx.last_tx_angle_valid);
  }
  /* +100 ms: settling completes, but BEFORE a post-settle 0x488 arrives, Nag must still leave 0x370 unmodified */
  ASSERT_EQ(fsd_hybrid_set_runtime_modes(&ctx, -1, (int8_t)FSD_NAG_MODE_KILL, sim.now_us), FSD_HOST_OK);
  {
    sim.now_us += 20000U; /* +100 ms since split */
    FsdCanPacket p39b_nag = make_0x39b(FSD_AP_ACTIVE_FSD, 0U, 2U, 0U, 0U, 80U, sim.cnt_39b++ & 0x0FU, sim.now_us);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p39b_nag);
    ASSERT_TRUE(ctx.intercept_settled);
    ASSERT_TRUE(!ctx.last_tx_angle_valid);
    FsdCanPacket p370_before = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, 0U, false, true,
                                          sim.cnt_370++ & 0x0FU, sim.now_us);
    const FsdCanPacket orig_370 = p370_before;
    ASSERT_EQ(fsd_hybrid_process_rx_and_fwd(&ctx, &p370_before), FSD_BUS_AP_PARTY);
    ASSERT_EQ(memcmp(p370_before.data, orig_370.data, 8U), 0); /* Nag held off until valid post-settle 0x488 */
  }
  /* First post-settle 0x488 forwards unmodified and records the fresh post-split TX ref */
  {
    const uint8_t next_cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket expected = make_0x488(1.0f, FSD_STEER_CTRL_FSD, true, 0U, next_cnt, sim.now_us + 20000U);
    FsdCanPacket out = {0};
    int dest = -1;
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.5f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
    ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_TRUE(ctx.intercept_settled);
    ASSERT_TRUE(ctx.last_tx_angle_valid);
  }
  /* With post-settle TX ref valid, Nag can now modify forwarded 0x370 when hands-on=0 and DAS requests hands */
  {
    sim.now_us += 10000U;
    FsdCanPacket p39b_nag = make_0x39b(FSD_AP_ACTIVE_FSD, 0U, 2U, 0U, 0U, 80U, sim.cnt_39b++ & 0x0FU, sim.now_us);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p39b_nag);
    FsdCanPacket p370_after = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, 0U, false, true,
                                         sim.cnt_370++ & 0x0FU, sim.now_us);
    const FsdCanPacket orig_370 = p370_after;
    ASSERT_EQ(fsd_hybrid_process_rx_and_fwd(&ctx, &p370_after), FSD_BUS_AP_PARTY);
    ASSERT_TRUE(memcmp(p370_after.data, orig_370.data, 8U) != 0);
    ASSERT_EQ(fsd_hybrid_set_runtime_modes(&ctx, -1, (int8_t)FSD_NAG_MODE_OFF, sim.now_us), FSD_HOST_OK);
  }
  /* +120 ms: settled with a fresh post-split TX ref, coop modification is now permitted */
  {
    FsdCanPacket out = {0};
    int dest = -1;
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.5f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    ASSERT_TRUE(ctx.last_0x488_modified);
  }

  /* Turning it back off never drops an armed relay; it only affects the next arming */
  ASSERT_EQ(fsd_hybrid_set_arm_policy(&ctx, 0U, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(ctx.cfg.arm_while_ap_active, 0U);
  ASSERT_TRUE(fsd_config_validate(&ctx.cfg));
  ASSERT_TRUE(fsd_hybrid_want_relay_intercept(&ctx));
}

int main(void) {
  test_arm_while_ap_active_policy();
  test_runtime_coop_withdrawal();
  test_deferred_relay_intercept_while_oem_active();
  test_m2_passthrough_mode_never_modifies_0x488();
  test_hw4_fsd_coop_active_return_and_hard_exits();
  test_intervention_timeout_ramps_smoothly_and_latches();
  test_ten_second_window_includes_brief_releases();
  test_high_g_oem_curve_passes_unmodified_without_fault();
  test_unknown_proto_never_modifies();
  test_first_frame_rate_reference_is_last_tx();
  test_high_g_proactive_withdrawal();
  test_brake_disengage_reentry_latch();
  test_extended_frame_never_transformed();
  test_transient_hard_pull_between_0x488_frames_latches();
  test_return_completion_respects_exact_iso_integer_bound();
  printf("test_hybrid_fsm: PASS\n");
  return 0;
}
