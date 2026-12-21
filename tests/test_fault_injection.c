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

static void test_reverse_speed_magnitude(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  for (int scenario = 0; scenario < 4; scenario++) {
    FsdHybridContext ctx;
    TestBusSim sim = {0};
    fsd_hybrid_init(&ctx, &cfg);
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 0.0f);
    const uint8_t gear = (scenario == 1) ? FSD_GEAR_D : FSD_GEAR_R;
    FsdCanPacket g = make_0x118(gear, sim.cnt_118++ & 15U, sim.now_us);
    fsd_hybrid_on_rx(&ctx, &g);
    sim.now_us += scenario == 2 ? 150000U : 20000U;
    FsdCanPacket di = make_0x257(-1.0222f, false, sim.cnt_257++ & 15U, sim.now_us);
    FsdCanPacket esp = make_0x155(scenario == 3 ? 4.0f : 1.1111f, true, false, sim.cnt_155++ & 15U, sim.now_us);
    fsd_hybrid_on_rx(&ctx, &di);
    fsd_hybrid_on_rx(&ctx, &esp);
    if (scenario == 0) {
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
      ASSERT_TRUE(ctx.safety.v_di_mps < 0.0f);
      ctx.last_das_status.autopilot_state = FSD_AP_ACTIVE_FSD;
      ctx.last_epas.eac_status = FSD_EAC_ACTIVE;
      ctx.last_epas.torque_nm = 1.5f;
      FsdCanPacket cmd = make_0x488(2.0f, FSD_STEER_CTRL_FSD, true, 0U, 0U, sim.now_us);
      const FsdCanPacket orig = cmd;
      ASSERT_EQ(fsd_hybrid_fwd_transform(&ctx, &cmd), FSD_BUS_PARTY);
      ASSERT_EQ(memcmp(cmd.data, orig.data, 4U), 0);
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
      sim.now_us += 20000U;
      g = make_0x118(FSD_GEAR_D, sim.cnt_118++ & 15U, sim.now_us);
      fsd_hybrid_on_rx(&ctx, &g);
      esp = make_0x155(1.1111f, true, false, sim.cnt_155++ & 15U, sim.now_us);
      fsd_hybrid_on_rx(&ctx, &esp);
      ASSERT_TRUE(ctx.rolling_from_reverse);
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
      ASSERT_EQ(fsd_hybrid_fwd_transform(&ctx, &cmd), FSD_BUS_PARTY);
      ASSERT_EQ(memcmp(cmd.data, orig.data, 4U), 0);
      di = make_0x257(0.0f, false, sim.cnt_257++ & 15U, sim.now_us);
      fsd_hybrid_on_rx(&ctx, &di);
      ASSERT_TRUE(!ctx.rolling_from_reverse);
    } else {
      ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
      ASSERT_TRUE((ctx.fault_mask & FSD_FAULT_SPEED_MISMATCH) != 0U);
    }
  }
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

  /* 0x221 merely going silent (timeout) must NOT clear the latched fault */
  sim.now_us += 2500000U;
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 12600U);
  ASSERT_TRUE(!ctx.ignition_drive);
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);

  /* Corrupt-checksum ignition-off frames are ignored */
  for (int i = 0; i < 3; i++) {
    FsdCanPacket bad = make_0x221(0U, sim.cnt_221++ & 0x0FU, sim.now_us);
    bad.data[7] ^= 0x5AU;
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad);
  }
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 12600U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);

  /* Positively validated consecutive ignition-off 0x221 clears latch back to BOOT_BYPASS */
  sim_feed_0x221(&ctx, &sim, 0U);
  sim_feed_0x221(&ctx, &sim, 0U);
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


static void test_corrupt_0x221_never_sets_ignition(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  for (int i = 0; i < 5; i++) {
    sim.now_us += 100000U;
    FsdCanPacket bad = make_0x221(3U, sim.cnt_221++ & 0x0FU, sim.now_us);
    bad.data[7] ^= 0x01U;
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad);
  }
  ASSERT_TRUE(!ctx.ignition_drive);
  ASSERT_TRUE(!ctx.lv_power_valid);
  ASSERT_TRUE(!ctx.lv_power_seen);
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_BOOT_BYPASS);
}

static void test_aeb_fault_and_sna_inhibit_coop(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  for (uint8_t aeb = 2U; aeb <= 3U; aeb++) {
    FsdHybridContext ctx;
    TestBusSim sim = {0};
    fsd_hybrid_init(&ctx, &cfg);
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);
    FsdCanPacket out = {0};
    int dest = -1;
    for (int i = 0; i < 10; i++) {
      const uint8_t cnt = sim.cnt_488 & 0x0FU;
      const FsdCanPacket expected = make_0x488(2.0f, FSD_STEER_CTRL_FSD, true, 0U, cnt, sim.now_us + 20000U);
      sim_feed_healthy_cycle(&ctx, &sim, 25.0f, 2.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                             FSD_AP_ACTIVE_FSD, 2U, 4U, aeb, FSD_GEAR_D, 1U, 2.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
      ASSERT_EQ(dest, FSD_BUS_PARTY);
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
      ASSERT_EQ(memcmp(out.data, expected.data, 4U), 0);
    }
    FsdSteerEventV1 evt = {0};
    ASSERT_TRUE(fsd_steer_ring_pop(&ctx.steer_ring, &evt));
    while (fsd_steer_ring_pop(&ctx.steer_ring, &evt)) {
    }
    ASSERT_EQ(evt.guard_reason, FSD_GUARD_AEB);
  }
}

static void test_epas_50ms_stale_blocks_modification(void) {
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

  /* 0x488 keeps arriving at 50 Hz but 0x370 stops: after > 50 ms, OEM frames pass unmodified */
  bool saw_stale = false;
  for (int i = 0; i < 4; i++) {
    sim.now_us += 20000U;
    FsdCanPacket p488 = make_0x488(1.0f, FSD_STEER_CTRL_FSD, true, 0U, sim.cnt_488++ & 0x0FU, sim.now_us);
    const FsdCanPacket orig = p488;
    dest = fsd_hybrid_process_rx_and_fwd(&ctx, &p488);
    ASSERT_EQ(dest, FSD_BUS_PARTY);
    FsdSteerEventV1 evt = {0};
    while (fsd_steer_ring_pop(&ctx.steer_ring, &evt)) {
    }
    if (i >= 2) { /* 60 ms+ since last 0x370 */
      ASSERT_EQ(memcmp(p488.data, orig.data, 4U), 0);
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
      ASSERT_EQ(evt.guard_reason, FSD_GUARD_RX_STALE);
      saw_stale = true;
    }
  }
  ASSERT_TRUE(saw_stale);
}

static void test_arming_requires_continuous_samples(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_feed_0x221(&ctx, &sim, 3U);
  sim_feed_0x221(&ctx, &sim, 3U);
  /* One cycle of every message, then a long healthy wait without new samples */
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                         FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  for (int i = 0; i < 6; i++) {
    sim.now_us += 100000U;
    sim_feed_0x221(&ctx, &sim, 3U);
    fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_TRUE(!fsd_safety_arming_samples_ok(&ctx.safety));
}

static void test_arming_blocks_after_min_samples_followed_by_500ms_silence(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);

  /* Feed enough healthy frames to satisfy min_samples and enter ARMING_WAIT */
  for (int i = 0; i < 8; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                           FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
    if ((i % 4) == 0) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    }
  }
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_TRUE(fsd_safety_arming_samples_ok(&ctx.safety));
  ASSERT_TRUE(ctx.healthy_window_active);

  /* 600 ms of silence on all critical streams (< 1 s timeout, > 500 ms arming window): must NOT arm */
  for (int i = 0; i < 6; i++) {
    sim.now_us += 100000U;
    sim_feed_0x221(&ctx, &sim, 3U);
    fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
    ASSERT_TRUE(!ctx.healthy_window_active);
  }

  /* A single 0x370 after the gap resets valid_samples to 1 (cannot reuse pre-gap streak) */
  FsdCanPacket p370 = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, 0U, false, true,
                                 sim.cnt_370++ & 0x0FU, sim.now_us);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p370);
  ASSERT_EQ(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].valid_samples, 1U);
}

static void test_arming_gap_and_recovery_between_ticks_resets_window(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);

  /* Enter ARMING_WAIT and run 400 ms of clean streaming (just short of 500 ms arming window) */
  for (int i = 0; i < 6; i++) {
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                           FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
  }
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U); /* BOOT_BYPASS -> ARMING_WAIT */
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);

  for (int tick = 0; tick < 5; tick++) { /* tick 0 starts window; tick 4 is +400 ms into window */
    for (int i = 0; i < 5; i++) {
      sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                             FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
    }
    fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  }
  ASSERT_TRUE(ctx.healthy_window_active);
  const uint32_t orig_since = ctx.healthy_since_us;

  /*
   * Between the +400 ms and +500 ms 10 Hz ticks:
   * - 0x370 goes silent for 60 ms (> 50 ms coop_fresh_us),
   * - then 5 consecutive valid 100 Hz 0x370 recovery frames arrive at +60, +70, +80, +90, +100 ms
   *   so valid_samples is back to 5 and coop_fresh is true right at the +500 ms tick!
   */
  const uint32_t t_base = sim.now_us;
  for (int step = 1; step <= 5; step++) {
    const uint32_t ts = t_base + (uint32_t)(step * 20000);
    sim.now_us = ts;
    FsdCanPacket p221 = make_0x221(3U, sim.cnt_221++ & 0x0FU, ts);
    FsdCanPacket p118 = make_0x118(FSD_GEAR_D, sim.cnt_118++ & 0x0FU, ts);
    FsdCanPacket p257 = make_0x257(20.0f, false, sim.cnt_257++ & 0x0FU, ts);
    FsdCanPacket p155 = make_0x155(20.0f, true, false, sim.cnt_155++ & 0x0FU, ts);
    FsdCanPacket p145 = make_0x145(1U, sim.cnt_145++ & 0x0FU, ts);
    FsdCanPacket p286 = make_0x286(1U, 0U, sim.cnt_286++ & 0x0FU, ts);
    FsdCanPacket p2b9 = make_0x2b9(90.0f, 0U, 0U, -0.5f, 0.5f, sim.cnt_2b9++ & 0x07U, ts);
    FsdCanPacket p39b = make_0x39b(FSD_AP_AVAILABLE, 0U, 0U, 0U, 0U, 80U, sim.cnt_39b++ & 0x0FU, ts);
    FsdCanPacket p488 = make_0x488(0.0f, 0U, true, 0U, sim.cnt_488++ & 0x0FU, ts);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p221);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p118);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p257);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p155);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p145);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p286);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p2b9);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p39b);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p488);
    if (step >= 3) { /* 60 ms gap, then 5 recovery frames at +60, +70, +80, +90, +100 ms */
      if (step > 3) {
        FsdCanPacket p370_mid = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, 0U, false, true,
                                           sim.cnt_370++ & 0x0FU, ts - 10000U);
        (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p370_mid);
      }
      FsdCanPacket p370 = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, 0U, false, true,
                                     sim.cnt_370++ & 0x0FU, ts);
      (void)fsd_hybrid_process_rx_and_fwd(&ctx, &p370);
    }
  }
  ASSERT_TRUE(fsd_safety_coop_fresh(&ctx.safety, sim.now_us));
  ASSERT_TRUE(fsd_safety_arming_samples_ok(&ctx.safety));

  /* The +500 ms tick must NOT arm using the pre-gap window; it must restart healthy_since_us */
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_TRUE(ctx.healthy_window_active);
  ASSERT_EQ(ctx.healthy_since_us, sim.now_us);
  ASSERT_TRUE(ctx.healthy_since_us != orig_since);

  /* Another uninterrupted 500 ms after recovery then arms cleanly */
  for (int tick = 0; tick < 5; tick++) {
    for (int i = 0; i < 5; i++) {
      sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                             FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
    }
    fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
}

static void idle_cycle(FsdHybridContext *ctx, TestBusSim *sim) {
  sim_feed_healthy_cycle(ctx, sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                         FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
}

static void idle_ticks(FsdHybridContext *ctx, TestBusSim *sim, int ticks) {
  for (int t = 0; t < ticks; t++) {
    for (int i = 0; i < 5; i++) {
      idle_cycle(ctx, sim);
    }
    fsd_hybrid_tick_10hz(ctx, sim->now_us, true, 13800U);
  }
}

/* Valid counter; either a corrupt checksum or (valid checksum) SAS QF invalid */
static FsdCanPacket bad_0x370(TestBusSim *sim, bool corrupt_checksum) {
  FsdCanPacket p = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, 0U, false, corrupt_checksum,
                              (uint8_t)(sim->cnt_370++ & 0x0FU), sim->now_us);
  if (corrupt_checksum) {
    p.data[7] ^= 0x5AU;
  }
  return p;
}

/* One bad checksum / QF frame right before the 10 Hz tick only rejects that sample */
static void test_single_bad_frame_at_tick_rejects_sample_only(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  for (int corrupt = 0; corrupt < 2; corrupt++) {
    FsdHybridContext ctx;
    TestBusSim sim = {0};
    fsd_hybrid_init(&ctx, &cfg);
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
    const uint32_t invalid_before = ctx.safety.rx_invalid_cnt;
    const uint32_t ts_before = ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].last_ts_us;

    sim.now_us += 10000U;
    FsdCanPacket bad = bad_0x370(&sim, corrupt != 0);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad);
    ASSERT_TRUE(!ctx.last_epas_rx_valid);
    ASSERT_TRUE(!fsd_safety_slot_valid(&ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS]));
    ASSERT_TRUE(!fsd_safety_coop_fresh(&ctx.safety, sim.now_us));
    ASSERT_EQ(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].last_ts_us, ts_before);
    ASSERT_EQ(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].valid_samples, 0U);
    ASSERT_EQ(ctx.safety.rx_invalid_cnt, invalid_before + 1U);

    fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);

    /* A coop-eligible 0x488 in this window passes unmodified (RX_STALE) instead of faulting */
    ctx.last_das_status.autopilot_state = FSD_AP_ACTIVE_FSD;
    ctx.last_epas.eac_status = FSD_EAC_ACTIVE;
    ctx.last_epas.torque_nm = 1.5f;
    FsdCanPacket cmd = make_0x488(2.0f, FSD_STEER_CTRL_FSD, true, 0U, sim.cnt_488++ & 0x0FU, sim.now_us);
    const FsdCanPacket orig = cmd;
    ASSERT_EQ(fsd_hybrid_process_rx_and_fwd(&ctx, &cmd), FSD_BUS_PARTY);
    ASSERT_EQ(memcmp(cmd.data, orig.data, 4U), 0);
    FsdSteerEventV1 evt = {0};
    while (fsd_steer_ring_pop(&ctx.steer_ring, &evt)) {
    }
    ASSERT_EQ(evt.guard_reason, FSD_GUARD_RX_STALE);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);

    /* Clean frames resume: still armed, no fault */
    idle_ticks(&ctx, &sim, 10);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
    ASSERT_TRUE(ctx.last_epas_rx_valid);

    /* Four consecutive bad frames followed by clean advancing frames must NOT fault (no double-charge) */
    for (int i = 0; i < 4; i++) {
      sim.now_us += 10000U;
      bad = bad_0x370(&sim, corrupt != 0);
      (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad);
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
      ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
    }
    ASSERT_EQ(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].wrong_counters, 4U);
    /* Next valid frame with advancing counter resyncs without tripping wrong_counters == 5 */
    sim.now_us += 10000U;
    FsdCanPacket ok_resync = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, 0U, false, true,
                                        sim.cnt_370++ & 0x0FU, sim.now_us);
    ASSERT_EQ(fsd_hybrid_process_rx_and_fwd(&ctx, &ok_resync), FSD_BUS_AP_PARTY);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
    ASSERT_EQ(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].wrong_counters, (corrupt != 0) ? 4U : 3U);
    idle_ticks(&ctx, &sim, 10);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].wrong_counters, 0U);

    /* Five consecutive bad frames are a hard RX_INVALID fault (not a timeout) */
    for (int i = 0; i < 5; i++) {
      sim.now_us += 10000U;
      bad = bad_0x370(&sim, corrupt != 0);
      (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad);
    }
    ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
    ASSERT_EQ(ctx.fault_mask, FSD_FAULT_RX_INVALID);
  }

  /* Bad-checksum -> checksum-valid QF=0 must clear resync_counter so a subsequent counter skip is caught */
  {
    FsdHybridContext ctx;
    TestBusSim sim = {0};
    fsd_hybrid_init(&ctx, &cfg);
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
    sim.now_us += 10000U;
    FsdCanPacket bad_csum = bad_0x370(&sim, true);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad_csum);
    ASSERT_TRUE(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].resync_counter);
    sim.now_us += 10000U;
    FsdCanPacket bad_qf = bad_0x370(&sim, false); /* checksum-valid, QF=0 -> restores trusted counter baseline */
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad_qf);
    ASSERT_TRUE(!ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].resync_counter);
    ASSERT_EQ(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].wrong_counters, 2U);
    sim.now_us += 10000U;
    sim.cnt_370 = (uint8_t)((sim.cnt_370 + 2U) & 0x0FU); /* genuine counter skip */
    FsdCanPacket skipped = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, 0U, false, true,
                                      sim.cnt_370++ & 0x0FU, sim.now_us);
    (void)fsd_hybrid_process_rx_and_fwd(&ctx, &skipped);
    ASSERT_EQ(ctx.safety.slots[FSD_RX_SLOT_EPAS_STATUS].wrong_counters, 3U);
  }

  /* Pure silence > 1 s is attributed to RX_TIMEOUT only */
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
  for (int i = 0; i < 11; i++) {
    sim.now_us += 100000U;
    sim_feed_0x221(&ctx, &sim, 3U);
    fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    ASSERT_EQ(ctx.state, (i < 10) ? HYBRID_STATE_PASSTHROUGH : HYBRID_STATE_FAULT_BYPASS);
  }
  ASSERT_EQ(ctx.fault_mask, FSD_FAULT_RX_TIMEOUT);
}

typedef enum {
  INJ_RX_TIMEOUT = 0,
  INJ_RX_INVALID,
  INJ_SPEED_MISMATCH,
  INJ_FWD_TX_FAILURE,
  INJ_OEM_AP_FAULT,
  INJ_EPAS_FAULT,
  INJ_COUNT
} InjectKind;

/* 20 ms of traffic that keeps (or creates, while armed) the given fault condition */
static void faulting_cycle(FsdHybridContext *ctx, TestBusSim *sim, InjectKind kind) {
  switch (kind) {
    case INJ_RX_TIMEOUT:
      sim->now_us += 20000U;
      sim_feed_0x221(ctx, sim, 3U);
      break;
    case INJ_RX_INVALID:
      idle_cycle(ctx, sim);
      for (int i = 0; i < 2; i++) {
        FsdCanPacket bad = bad_0x370(sim, true);
        (void)fsd_hybrid_process_rx_and_fwd(ctx, &bad);
      }
      break;
    case INJ_SPEED_MISMATCH: {
      idle_cycle(ctx, sim);
      FsdCanPacket esp = make_0x155(25.0f, true, false, sim->cnt_155++ & 0x0FU, sim->now_us);
      (void)fsd_hybrid_process_rx_and_fwd(ctx, &esp);
      break;
    }
    case INJ_OEM_AP_FAULT:
      sim_feed_healthy_cycle(ctx, sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE,
                             FSD_AP_FAULT, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
      break;
    case INJ_EPAS_FAULT:
      sim_feed_healthy_cycle(ctx, sim, 20.0f, 0.0f, 0.0f, 0U, FSD_EAC_FAULT,
                             FSD_AP_AVAILABLE, 1U, 0U, 0U, FSD_GEAR_D, 1U, 0.0f, 0U, true, NULL, NULL);
      break;
    default:
      idle_cycle(ctx, sim);
      break;
  }
}

static const uint32_t k_inject_bit[INJ_COUNT] = {
  FSD_FAULT_RX_TIMEOUT, FSD_FAULT_RX_INVALID, FSD_FAULT_SPEED_MISMATCH,
  FSD_FAULT_FWD_TX_FAILURE, FSD_FAULT_OEM_AP_FAULT, FSD_FAULT_EPAS_FAULT,
};

/* Healthy traffic until re-armed; asserts the 3 s read-only cooldown, then ARMING_WAIT -> PASSTHROUGH */
static void expect_auto_recovery(FsdHybridContext *ctx, TestBusSim *sim) {
  const uint32_t t0 = sim->now_us;
  uint32_t recovered_at = 0U;
  for (int tick = 0; (tick < 60) && (ctx->state != HYBRID_STATE_PASSTHROUGH); tick++) {
    for (int i = 0; i < 5; i++) {
      idle_cycle(ctx, sim);
    }
    fsd_hybrid_tick_10hz(ctx, sim->now_us, true, 13800U);
    ASSERT_TRUE(ctx->ignition_drive);
    const uint32_t elapsed = sim->now_us - t0;
    if (elapsed <= (FSD_FAULT_RECOVERY_HEALTHY_MS * 1000U)) {
      ASSERT_EQ(ctx->state, HYBRID_STATE_FAULT_BYPASS);
      ASSERT_TRUE(!fsd_hybrid_want_relay_intercept(ctx));
    }
    if ((recovered_at == 0U) && (ctx->state != HYBRID_STATE_FAULT_BYPASS)) {
      ASSERT_EQ(ctx->state, HYBRID_STATE_ARMING_WAIT);
      ASSERT_EQ(ctx->fault_mask, FSD_FAULT_NONE);
      recovered_at = elapsed;
    }
  }
  ASSERT_TRUE((recovered_at > (FSD_FAULT_RECOVERY_HEALTHY_MS * 1000U)) && (recovered_at <= 3500000U));
  ASSERT_EQ(ctx->state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx->fault_mask, FSD_FAULT_NONE);
}

static void test_recoverable_faults_auto_recover_while_driving(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  for (int k = 0; k < (int)INJ_COUNT; k++) {
    const InjectKind kind = (InjectKind)k;
    FsdHybridContext ctx;
    TestBusSim sim = {0};
    fsd_hybrid_init(&ctx, &cfg);
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);

    if (kind == INJ_FWD_TX_FAILURE) {
      fsd_hybrid_enter_fault(&ctx, FSD_FAULT_FWD_TX_FAILURE); /* raised by the firmware TX hook */
    } else if (kind == INJ_RX_TIMEOUT) {
      for (int i = 0; i < 60; i++) {
        faulting_cycle(&ctx, &sim, kind);
        if ((i % 5) == 4) {
          fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
        }
      }
    } else {
      faulting_cycle(&ctx, &sim, kind);
      if (kind == INJ_RX_INVALID) {
        for (int i = 0; i < 4; i++) {
          faulting_cycle(&ctx, &sim, kind);
        }
      }
    }
    ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
    ASSERT_EQ(ctx.fault_mask, k_inject_bit[k]);
    ASSERT_TRUE(!ctx.healthy_window_active);

    /* Still faulting for 4 s while driving: stays read-only bypass (FWD_TX_FAILURE has no RX symptom) */
    for (int i = 0; (kind != INJ_FWD_TX_FAILURE) && (i < 200); i++) {
      faulting_cycle(&ctx, &sim, kind);
      if ((i % 5) == 4) {
        fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
        ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
        ASSERT_TRUE(ctx.ignition_drive);
        ASSERT_TRUE(!ctx.healthy_window_active);
      }
    }
    expect_auto_recovery(&ctx, &sim);
  }
}

/* FWD_TX_FAILURE with healthy streams: exactly the 3 s cooldown, and a glitch restarts it */
static void test_recovery_cooldown_restarts_on_glitch(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
  fsd_hybrid_enter_fault(&ctx, FSD_FAULT_FWD_TX_FAILURE);
  expect_auto_recovery(&ctx, &sim);

  fsd_hybrid_enter_fault(&ctx, FSD_FAULT_FWD_TX_FAILURE);
  idle_ticks(&ctx, &sim, 20); /* 2 s into the cooldown */
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE(ctx.healthy_window_active);
  sim.now_us += 5000U;
  FsdCanPacket bad = bad_0x370(&sim, true);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad);
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE(!ctx.healthy_window_active);
  expect_auto_recovery(&ctx, &sim);
}

/* RELAY_MALFUNCTION / LIMITER_VIOLATION / INVALID_CONFIG never auto-recover while driving */
static void test_fatal_faults_never_auto_recover_while_driving(void) {
  const uint32_t fatal[] = {
    FSD_FAULT_RELAY_MALFUNCTION, FSD_FAULT_LIMITER_VIOLATION, FSD_FAULT_INVALID_CONFIG,
    FSD_FAULT_RELAY_MALFUNCTION | FSD_FAULT_RX_TIMEOUT,
  };
  const FsdHybridConfig cfg = fsd_config_default_m3();
  for (uint32_t f = 0U; f < (uint32_t)(sizeof(fatal) / sizeof(fatal[0])); f++) {
    FsdHybridContext ctx;
    TestBusSim sim = {0};
    fsd_hybrid_init(&ctx, &cfg);
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
    fsd_hybrid_enter_fault(&ctx, fatal[f]);
    for (int t = 0; t < 100; t++) { /* 10 s of perfectly healthy driving */
      idle_ticks(&ctx, &sim, 1);
      ASSERT_TRUE(ctx.ignition_drive);
      ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
      ASSERT_EQ(ctx.fault_mask, fatal[f]);
      ASSERT_TRUE(!fsd_hybrid_want_relay_intercept(&ctx));
    }
    /* Validated ignition-off still clears all but INVALID_CONFIG */
    sim_feed_0x221(&ctx, &sim, 0U);
    sim_feed_0x221(&ctx, &sim, 0U);
    fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    if ((fatal[f] & FSD_FAULT_INVALID_CONFIG) != 0U) {
      ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
    } else {
      ASSERT_EQ(ctx.state, HYBRID_STATE_BOOT_BYPASS);
      ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
    }
  }
}

/* Transient EPAS/AP fault followed by healthy frames within 100 ms must reset both recovery and arming windows */
static void test_transient_vehicle_fault_between_ticks_resets_windows(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);

  /* Enter FAULT_BYPASS via EPAS fault, then advance 2 s into cooldown */
  faulting_cycle(&ctx, &sim, INJ_EPAS_FAULT);
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  idle_ticks(&ctx, &sim, 20);
  ASSERT_TRUE(ctx.healthy_window_active);

  /* Inject 1 EPAS fault frame followed immediately by 4 healthy cycles (< 100 ms) before tick */
  faulting_cycle(&ctx, &sim, INJ_EPAS_FAULT);
  for (int i = 0; i < 4; i++) {
    idle_cycle(&ctx, &sim);
  }
  ASSERT_EQ(ctx.last_epas.eac_status, FSD_EAC_AVAILABLE); /* healthy frame already overwrote last_epas */
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE(!ctx.healthy_window_active); /* latched vehicle_fault_seen caught it */

  /* Recover to ARMING_WAIT, advance 400 ms (just short of 500 ms arming), then inject transient EPAS fault */
  idle_ticks(&ctx, &sim, 31);
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  idle_ticks(&ctx, &sim, 4);
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_TRUE(ctx.healthy_window_active);
  faulting_cycle(&ctx, &sim, INJ_EPAS_FAULT);
  for (int i = 0; i < 4; i++) {
    idle_cycle(&ctx, &sim);
  }
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_TRUE(!ctx.healthy_window_active); /* must NOT engage relay after transient vehicle fault */
}

/* Persistent TX-only FWD_TX_FAILURE retries at most FSD_FAULT_MAX_AUTO_RECOVERIES times, then latches until key-off */
static void test_persistent_tx_failure_auto_recovery_bounded(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);

  /* Repeated immediate TX failures: auto-recovers 3 times; harness drop / 0x221 timeout must NOT reset budget */
  for (uint8_t retry = 1U; retry <= FSD_FAULT_MAX_AUTO_RECOVERIES; retry++) {
    fsd_hybrid_enter_fault(&ctx, FSD_FAULT_FWD_TX_FAILURE);
    expect_auto_recovery(&ctx, &sim);
    ASSERT_EQ(ctx.auto_recovery_cnt, retry);
    if (retry == 1U) {
      /* Transient harness disconnect -> BOOT_BYPASS -> re-arm must keep auto_recovery_cnt == 1 */
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, false, 13800U);
      ASSERT_EQ(ctx.state, HYBRID_STATE_BOOT_BYPASS);
      ASSERT_EQ(ctx.auto_recovery_cnt, 1U);
      idle_ticks(&ctx, &sim, 10);
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
      ASSERT_EQ(ctx.auto_recovery_cnt, 1U);
    } else if (retry == 2U) {
      /* Silent 0x221 timeout (> 2 s) without validated ignition-off must keep auto_recovery_cnt == 2 */
      sim.now_us += 2500000U;
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
      ASSERT_EQ(ctx.state, HYBRID_STATE_BOOT_BYPASS);
      ASSERT_TRUE(!ctx.ignition_drive);
      ASSERT_EQ(ctx.auto_recovery_cnt, 2U);
      sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
      ASSERT_EQ(ctx.auto_recovery_cnt, 2U);
    }
  }
  /* 4th failure exceeds cap: stays latched in FAULT_BYPASS despite 10 s of healthy RX */
  fsd_hybrid_enter_fault(&ctx, FSD_FAULT_FWD_TX_FAILURE);
  for (int t = 0; t < 100; t++) {
    idle_ticks(&ctx, &sim, 1);
    ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
    ASSERT_EQ(ctx.fault_mask, FSD_FAULT_FWD_TX_FAILURE);
    ASSERT_TRUE(!fsd_hybrid_want_relay_intercept(&ctx));
  }
  /* Validated ignition-off clears fault and resets retry budget */
  sim_feed_0x221(&ctx, &sim, 0U);
  sim_feed_0x221(&ctx, &sim, 0U);
  fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
  ASSERT_EQ(ctx.state, HYBRID_STATE_BOOT_BYPASS);
  ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
  ASSERT_EQ(ctx.auto_recovery_cnt, 0U);

  /* Fault-free intercept for >= 30 s also resets auto_recovery_cnt */
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
  fsd_hybrid_enter_fault(&ctx, FSD_FAULT_FWD_TX_FAILURE);
  expect_auto_recovery(&ctx, &sim);
  ASSERT_EQ(ctx.auto_recovery_cnt, 1U);
  idle_ticks(&ctx, &sim, 305); /* 30.5 s of fault-free intercept */
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.auto_recovery_cnt, 0U);
}

/* One bad 0x370 during COOP_ACTIVE exits to PASSTHROUGH and latches re-entry until deadzone release */
static void test_bad_frame_during_coop_latches_reentry(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdHybridContext ctx;
  TestBusSim sim = {0};
  fsd_hybrid_init(&ctx, &cfg);
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);

  FsdCanPacket out = {0};
  int dest = -1;
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);

  /* Inject one corrupt 0x370: next 0x488 exits via RX_STALE and arms disengage_reentry_latch */
  sim.now_us += 10000U;
  FsdCanPacket bad = bad_0x370(&sim, true);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &bad);
  sim.now_us += 10000U;
  FsdCanPacket cmd = make_0x488(1.0f, FSD_STEER_CTRL_FSD, true, 0U, sim.cnt_488++ & 0x0FU, sim.now_us);
  const FsdCanPacket orig = cmd;
  ASSERT_EQ(fsd_hybrid_process_rx_and_fwd(&ctx, &cmd), FSD_BUS_PARTY);
  ASSERT_EQ(memcmp(cmd.data, orig.data, 4U), 0);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(ctx.disengage_reentry_latch);

  /* Clean frames resume with driver torque still held: must NOT chatter back into COOP_ACTIVE */
  for (int i = 0; i < 5; i++) {
    const uint8_t cnt = sim.cnt_488 & 0x0FU;
    const FsdCanPacket exp = make_0x488(1.0f, FSD_STEER_CTRL_FSD, true, 0U, cnt, sim.now_us + 20000U);
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(memcmp(out.data, exp.data, 4U), 0);
  }
  /* Releasing into deadzone clears the latch and permits fresh coop entry */
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 0.1f, 0U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_TRUE(!ctx.disengage_reentry_latch);
  sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
}

/* EPAS_FAULT or OEM_AP_FAULT raised during active coop stays latched until validated ignition-off */
static void test_coop_induced_vehicle_fault_never_auto_recovers(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  const InjectKind kinds[2] = {INJ_EPAS_FAULT, INJ_OEM_AP_FAULT};
  for (int k = 0; k < 2; k++) {
    FsdHybridContext ctx;
    TestBusSim sim = {0};
    fsd_hybrid_init(&ctx, &cfg);
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 20.0f);
    sim_feed_healthy_cycle(&ctx, &sim, 20.0f, 0.0f, 1.8f, 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 1.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    faulting_cycle(&ctx, &sim, kinds[k]);
    ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
    ASSERT_TRUE(ctx.nonrecoverable_fault);
    /* 10 s of healthy driving must NOT auto-recover */
    for (int t = 0; t < 100; t++) {
      idle_ticks(&ctx, &sim, 1);
      ASSERT_EQ(ctx.state, HYBRID_STATE_FAULT_BYPASS);
      ASSERT_TRUE(!fsd_hybrid_want_relay_intercept(&ctx));
    }
    /* Validated ignition-off clears it */
    sim_feed_0x221(&ctx, &sim, 0U);
    sim_feed_0x221(&ctx, &sim, 0U);
    fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    ASSERT_EQ(ctx.state, HYBRID_STATE_BOOT_BYPASS);
    ASSERT_EQ(ctx.fault_mask, FSD_FAULT_NONE);
    ASSERT_TRUE(!ctx.nonrecoverable_fault);
  }
}

int main(void) {
  test_single_bad_frame_at_tick_rejects_sample_only();
  test_bad_frame_during_coop_latches_reentry();
  test_coop_induced_vehicle_fault_never_auto_recovers();
  test_recoverable_faults_auto_recover_while_driving();
  test_recovery_cooldown_restarts_on_glitch();
  test_transient_vehicle_fault_between_ticks_resets_windows();
  test_persistent_tx_failure_auto_recovery_bounded();
  test_fatal_faults_never_auto_recover_while_driving();
  test_can_timeout_drops_to_physical_bypass();
  test_speed_mismatch_triggers_fault_bypass();
  test_reverse_speed_magnitude();
  test_five_wrong_counters_triggers_fault_bypass();
  test_oem_ap_fault_epas_fault_and_ignition_cycle_recovery();
  test_corrupt_init_config_fails_safe();
  test_corrupt_0x221_never_sets_ignition();
  test_aeb_fault_and_sna_inhibit_coop();
  test_epas_50ms_stale_blocks_modification();
  test_arming_requires_continuous_samples();
  test_arming_blocks_after_min_samples_followed_by_500ms_silence();
  test_arming_gap_and_recovery_between_ticks_resets_window();
  printf("test_fault_injection: PASS\n");
  return 0;
}
