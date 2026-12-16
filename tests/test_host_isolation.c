#include "tests/test_helpers.h"

static void test_driving_read_only_host_lock(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);

  /* Read-only monitoring & fan control always allowed */
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_READ_TELEMETRY, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_READ_HEALTH, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_READ_FAULTS, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_READ_CAN_MIRROR, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_FAN_PWM, sim.now_us), FSD_HOST_OK);

  /* Maintenance writes locked while driving */
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, sim.now_us), FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_MCU_RESET, sim.now_us), FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_ENTER_DFU, sim.now_us), FSD_HOST_ERR_LOCKED_DRIVING);

  /* Vehicle CAN TX and safety mode override are permanently disabled for 845 */
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_WRITE_CAN_TX, sim.now_us), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_SAFETY_MODE, sim.now_us), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(ctx.host_stats.rejected_cnt, 5U);
}

static void test_parked_maintenance_unlock_and_config_update(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 0.0f);

  /* Park + standstill + idle OEM -> maintenance unlocked, CAN TX still permanently blocked */
  sim_feed_healthy_cycle(&ctx, &sim, 0.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                         FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_P, 1U, 0.0f, FSD_STEER_CTRL_NONE, true, NULL, NULL);

  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_MCU_RESET, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_ENTER_DFU, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_WRITE_CAN_TX, sim.now_us), FSD_HOST_ERR_DISABLED_IN_ROUTE1);

  FsdHybridConfig next_cfg = fsd_config_default_m3();
  next_cfg.deadzone_nm = 0.6f;
  fsd_config_seal(&next_cfg);
  ASSERT_EQ(fsd_hybrid_update_config_from_host(&ctx, &next_cfg, sim.now_us), FSD_HOST_OK);
  ASSERT_NEAR(ctx.cfg.deadzone_nm, 0.6f, 0.001f);

  /* Corrupt CRC config is rejected */
  next_cfg.crc32 ^= 0xFFU;
  ASSERT_TRUE(!fsd_config_validate(&next_cfg));
  ASSERT_EQ(fsd_hybrid_update_config_from_host(&ctx, &next_cfg, sim.now_us), FSD_HOST_ERR_UNKNOWN_CMD);
}

static void test_zero_backpressure_telemetry_and_no_heartbeat_dependence(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 22.0f);

  /* Drain arming telemetry packets, then simulate 845 going completely silent for 30 s */
  FsdTelemetryV1 drain = {0};
  while (fsd_telem_ring_pop(&ctx.telem_ring, &drain)) {
    ASSERT_TRUE(fsd_telem_verify(&drain));
  }

  /* Run 30 seconds (1500 ticks) with ZERO 845 interaction and ZERO telemetry reads */
  for (int i = 0; i < 1500; i++) {
    int dest = -1;
    sim_feed_healthy_cycle(&ctx, &sim, 22.0f, 1.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, NULL, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
    if ((i % 5) == 0) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13900U);
    }
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
  ASSERT_TRUE(ctx.telem_ring.overflow_cnt > 200U);

  /* Popping remaining buffered packets yields valid CRC32 frames */
  FsdTelemetryV1 t = {0};
  int popped = 0;
  while (fsd_telem_ring_pop(&ctx.telem_ring, &t)) {
    ASSERT_TRUE(fsd_telem_verify(&t));
    ASSERT_EQ(t.voltage_mv, 13900U);
    ASSERT_EQ(t.das_autopilot_state, FSD_AP_ACTIVE_FSD);
    popped++;
  }
  ASSERT_EQ(popped, (int)(FSD_TELEM_RING_CAP - 1U));
}

int main(void) {
  test_driving_read_only_host_lock();
  test_parked_maintenance_unlock_and_config_update();
  test_zero_backpressure_telemetry_and_no_heartbeat_dependence();
  printf("test_host_isolation: PASS\n");
  return 0;
}
