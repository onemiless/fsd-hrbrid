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
  }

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

int main(void) {
  test_deferred_relay_intercept_while_oem_active();
  test_m2_passthrough_mode_never_modifies_0x488();
  test_hw4_fsd_coop_active_return_and_hard_exits();
  test_intervention_timeout_ramps_smoothly_and_latches();
  test_high_g_oem_curve_passes_unmodified_without_fault();
  printf("test_hybrid_fsm: PASS\n");
  return 0;
}
