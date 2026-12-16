#include "tests/test_helpers.h"

static void test_can_timeout_drops_to_physical_bypass(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);

  /* Advance 1.2 s with only 0x221 ignition alive and no critical CAN frames */
  sim.now_us += 1200000U;
  FsdCanPacket p221 = make_0x221(3U, sim.cnt_221++ & 0x0FU, sim.now_us);
  fsd_hybrid_on_rx(&ctx, &p221);
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);

  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE((ctx.fault_mask & FSD_FAULT_RX_TIMEOUT) != 0U);
  ASSERT_TRUE(!fsd_hybrid_want_relay_intercept(&ctx));

  /* Forwarding returns DROP while hardware relay handles direct connection */
  FsdCanPacket p488 = make_0x488(0.0f, FSD_STEER_CTRL_FSD, true, 0U, 0U, sim.now_us);
  ASSERT_EQ(fsd_hybrid_fwd_transform(&ctx, &p488), FSD_BUS_DROP);
}

static void test_speed_mismatch_triggers_fault_bypass(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);

  sim.now_us += 20000U;
  FsdCanPacket p257 = make_0x257(25.0f, false, sim.cnt_257++ & 0x0FU, sim.now_us);
  FsdCanPacket p155 = make_0x155(20.0f, true, false, sim.cnt_155++ & 0x0FU, sim.now_us);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p257);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p155);

  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE((ctx.fault_mask & FSD_FAULT_SPEED_MISMATCH) != 0U);
  ASSERT_TRUE(!fsd_hybrid_want_relay_intercept(&ctx));
}

static void test_five_wrong_counters_triggers_fault_bypass(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);

  for (int i = 0; i < 5; i++) {
    sim.now_us += 20000U;
    /* Freeze counter at same value 5 times */
    FsdCanPacket p370 = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, 0U, false, true, 0U, sim.now_us);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p370);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE((ctx.fault_mask & FSD_FAULT_RX_INVALID) != 0U);
}

static void test_oem_ap_fault_epas_fault_and_ignition_cycle_recovery(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);

  /* OEM AP FAULT (14) immediately trips FAULT_BYPASS */
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.0f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_FAULT, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE((ctx.fault_mask & FSD_FAULT_OEM_AP_FAULT) != 0U);

  /* Stays latched while ignition_drive remains true */
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                         FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_P, 1U, 0.0f, FSD_STEER_CTRL_NONE, true, NULL, NULL);
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);

  /* Clean ignition off clears latch back to BOOT_BYPASS */
  sim.now_us += 2500000U;
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 12600U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_BOOT_BYPASS);
  ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);

  /* EPAS EAC_FAULT also trips FAULT_BYPASS */
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_FAULT,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE((ctx.fault_mask & FSD_FAULT_EPAS_FAULT) != 0U);
}

static void test_corrupt_init_config_fails_safe(void) {
  FsdHybridConfig bad = fsd_config_default_m3();
  bad.crc32 ^= 1U;
  FsdHybridContext ctx;
  fsd_hybrid_init(&ctx, &bad);
  ASSERT_EQ(ctx.cfg.enabled, 0U);
  ASSERT_TRUE((ctx.fault_mask & FSD_FAULT_INVALID_CONFIG) != 0U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_BOOT_BYPASS);
}

int main(void) {
  test_can_timeout_drops_to_physical_bypass();
  test_speed_mismatch_triggers_fault_bypass();
  test_five_wrong_counters_triggers_fault_bypass();
  test_oem_ap_fault_epas_fault_and_ignition_cycle_recovery();
  test_corrupt_init_config_fails_safe();
  printf("test_fault_injection: PASS\n");
  return 0;
}
