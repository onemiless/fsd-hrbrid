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

  /* Full config writes stay locked while driving */
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, sim.now_us), FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_MCU_RESET, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_ENTER_DFU, sim.now_us), FSD_HOST_OK);

  /* Vehicle CAN TX and safety mode override are permanently disabled for 845 */
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_WRITE_CAN_TX, sim.now_us), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_SAFETY_MODE, sim.now_us), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(ctx.host_stats.rejected_cnt, 3U);
}

static void test_reset_gate_by_state(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  fsd_hybrid_init(&ctx, &cfg);
  for (int i = HYBRID_STATE_BOOT_BYPASS; i <= HYBRID_STATE_FAULT_BYPASS; i++) {
    ctx.state = (FsdHybridState)i;
    const bool locked = (i == HYBRID_STATE_COOP_ACTIVE) || (i == HYBRID_STATE_COOP_RETURNING);
    const FsdHostGateResult expected = locked ? FSD_HOST_ERR_LOCKED_DRIVING : FSD_HOST_OK;
    ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_MCU_RESET, 0U), expected);
    ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_ENTER_DFU, 0U), expected);
    ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_RUNTIME_MODES, 0U), FSD_HOST_OK);
    ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, 0U), FSD_HOST_ERR_LOCKED_DRIVING);
    ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_WRITE_CAN_TX, 0U), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
    ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_SAFETY_MODE, 0U), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  }
  ASSERT_EQ(fsd_host_check_cmd(FSD_HOST_CMD_ENTER_DFU, NULL, NULL), FSD_HOST_ERR_LOCKED_DRIVING);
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


static void test_boot_and_ignition_loss_maintenance_fail_closed(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);

  /* Fresh boot with no CAN evidence at all: full config LOCKED */
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, 0U), FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_ENTER_DFU, 0U), FSD_HOST_OK);

  /* Driving at speed, then 0x221 drops out (ignition_drive times out): still LOCKED */
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
  sim.now_us += 2500000U;
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_TRUE(!ctx.ignition_drive);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, sim.now_us), FSD_HOST_ERR_LOCKED_DRIVING);

  /* Standstill evidence alone (no fresh 0x221, gear D) is not enough */
  for (int i = 0; i < 3; i++) {
    sim.now_us += 20000U;
    FsdCanPacket p155 = make_0x155(0.0f, true, true, sim.cnt_155++ & 0x0FU, sim.now_us);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p155);
    FsdCanPacket p257 = make_0x257(0.0f, false, sim.cnt_257++ & 0x0FU, sim.now_us);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p257);
  }
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, sim.now_us), FSD_HOST_ERR_LOCKED_DRIVING);

  /* Validated fresh ignition-off + fresh standstill: unlocked */
  sim_feed_0x221(&ctx, &sim, 0U);
  sim_feed_0x221(&ctx, &sim, 0U);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, sim.now_us), FSD_HOST_OK);

  /* ESP_B goes stale -> LOCKED again */
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, sim.now_us + 300000U),
            FSD_HOST_ERR_LOCKED_DRIVING);

  /* Direct gate check: missing fields default to LOCKED */
  const FsdHostGateContext empty = {0};
  ASSERT_TRUE(!fsd_host_maintenance_unlocked(&empty));
}

static void test_maintenance_evidence_cannot_revive_after_uint32_wrap(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim.now_us = 1000000U;

  /* Establish fresh parked + ignition-off evidence */
  sim_feed_0x221(&ctx, &sim, 0U);
  sim_feed_0x221(&ctx, &sim, 0U);
  FsdCanPacket p118 = make_0x118(FSD_GEAR_P, sim.cnt_118++ & 0x0FU, sim.now_us);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p118);
  FsdCanPacket p155 = make_0x155(0.0f, true, true, sim.cnt_155++ & 0x0FU, sim.now_us);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p155);
  FsdCanPacket p257 = make_0x257(0.0f, false, sim.cnt_257++ & 0x0FU, sim.now_us);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p257);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_ENTER_DFU, sim.now_us), FSD_HOST_OK);

  /* Silence > 2 s: 10 Hz tick actively clears stale validity flags */
  const uint32_t parked_ts = sim.now_us;
  sim.now_us += 2500000U;
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 12500U);
  ASSERT_TRUE(!ctx.lv_power_valid);
  ASSERT_TRUE(!ctx.gear_fresh);
  ASSERT_TRUE(ctx.safety.slots[FSD_RX_SLOT_ESP_B].lagging);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_ENTER_DFU, sim.now_us), FSD_HOST_OK);

  /* After 71.6 min uint32_t wrap back near parked_ts, stale evidence must NOT revive */
  const uint32_t wrapped_now = parked_ts + 10000U;
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_SET_CONFIG_FLASH, wrapped_now), FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(fsd_hybrid_check_host_cmd(&ctx, FSD_HOST_CMD_ENTER_DFU, wrapped_now), FSD_HOST_OK);
}

static void test_steer_event_ring_per_0x488(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);
  FsdSteerEventV1 evt = {0};
  while (fsd_steer_ring_pop(&ctx.steer_ring, &evt)) {
    ASSERT_TRUE(fsd_steer_evt_verify(&evt));
  }

  FsdCanPacket out = {0};
  int dest = -1;
  const uint8_t cnt = sim.cnt_488 & 0x0FU;
  sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 1.5f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_TRUE(fsd_steer_ring_pop(&ctx.steer_ring, &evt));
  ASSERT_TRUE(fsd_steer_evt_verify(&evt));
  ASSERT_EQ(evt.magic, FSD_STEER_EVT_MAGIC);
  ASSERT_EQ(evt.counter, cnt);
  ASSERT_EQ(evt.state, HYBRID_STATE_COOP_ACTIVE);
  ASSERT_EQ(evt.dest_bus, FSD_BUS_PARTY);
  ASSERT_EQ(evt.modified, 1U);
  ASSERT_EQ(evt.steer_proto, FSD_STEER_PROTO_THREE_BIT);
  ASSERT_EQ(evt.ctrl_type, FSD_STEER_CTRL_FSD);
  ASSERT_EQ(evt.orig_angle_01deg, 20);
  ASSERT_EQ(evt.meas_angle_01deg, 15);
  ASSERT_EQ(evt.driver_torque_cnm, 180);
  ASSERT_EQ(evt.v_ego_cms, 2500U);
  ASSERT_EQ(evt.ts_us, out.ts_us);

  /* Tamper detection */
  evt.out_angle_01deg++;
  ASSERT_TRUE(!fsd_steer_evt_verify(&evt));

  /* Non-blocking drop-on-full */
  for (int i = 0; i < 100; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, NULL, &dest);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
  }
  ASSERT_TRUE(ctx.steer_ring.overflow_cnt > 30U);
  int popped = 0;
  uint32_t prev_seq = 0U;
  while (fsd_steer_ring_pop(&ctx.steer_ring, &evt)) {
    ASSERT_TRUE(fsd_steer_evt_verify(&evt));
    if (popped > 0) {
      ASSERT_EQ(evt.seq, prev_seq + 1U);
    }
    prev_seq = evt.seq;
    popped++;
  }
  ASSERT_EQ(popped, (int)(FSD_STEER_EVT_RING_CAP - 1U));
}

/* The nag only rewrites the forwarded Bus 0 -> Bus 2 copy of 0x370; the real frame to safety is untouched. */
static void test_forwarded_0x370_nag_rewrite(void) {
  FsdHybridConfig cfg = fsd_config_default_m3();
  cfg.nag_mode = FSD_NAG_MODE_KILL;
  fsd_config_seal(&cfg);
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);

  /* DAS requires hands (request 3 = VISUAL), fresh and AP active */
  fsd_tesla_nag_on_das(&ctx.nag, FSD_AP_ACTIVE_FSD, 3U, sim.now_us);

  /* Forwarded Bus 0 -> Bus 2 copy of a real 0x370 (zero driver torque, hands off) is rewritten */
  FsdCanPacket p = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, 0U, false, true, 2U, sim.now_us + 100U);
  const int dest = fsd_hybrid_process_rx_and_fwd(&ctx, &p);
  ASSERT_EQ(dest, FSD_BUS_AP_PARTY);
  ASSERT_EQ((p.data[4] >> 6U) & 0x03U, 1U);           /* handsOnLevel forced to 1 */
  ASSERT_TRUE(fsd_tesla_verify_checksum(&p));
  ASSERT_NEAR(ctx.last_epas.torque_nm, 0.0f, 0.001f); /* real 0x370 fed to safety is untouched */

  /* With nag OFF the forwarded 0x370 is byte-identical to the OEM frame */
  ctx.cfg.nag_mode = FSD_NAG_MODE_OFF;
  fsd_tesla_nag_on_das(&ctx.nag, FSD_AP_ACTIVE_FSD, 3U, sim.now_us);
  FsdCanPacket q = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, 0U, false, true, 3U, sim.now_us + 200U);
  const FsdCanPacket qbefore = q;
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &q);
  ASSERT_EQ(memcmp(&qbefore, &q, sizeof(q)), 0);
}

int main(void) {
  test_driving_read_only_host_lock();
  test_reset_gate_by_state();
  test_parked_maintenance_unlock_and_config_update();
  test_zero_backpressure_telemetry_and_no_heartbeat_dependence();
  test_boot_and_ignition_loss_maintenance_fail_closed();
  test_maintenance_evidence_cannot_revive_after_uint32_wrap();
  test_steer_event_ring_per_0x488();
  test_forwarded_0x370_nag_rewrite();
  printf("test_host_isolation: PASS\n");
  return 0;
}
