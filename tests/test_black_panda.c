#define FSD_BLACK_PANDA 1
#define FSD_ALLOW_M3_COOP 1
#define FSD_DEFAULT_COOP_ENABLED 1
#include "tests/test_helpers.h"
#include "firmware/app/hybrid_bridge.h"

static bool mirror(const CANPacket_t *rx) { return rx->addr == 0x3DFU; }
static unsigned cancellations;
static bool cancel(void) { cancellations++; return true; }

static void discard_steer_events(FsdHybridContext *ctx) {
  FsdSteerEventV1 evt;
  while (fsd_steer_ring_pop(&ctx->steer_ring, &evt)) {}
}

static int check_steer_output(FsdHybridContext *ctx, const FsdCanPacket *out, int dest, FsdGuardReason guard) {
  FsdSteerEventV1 evt;
  ASSERT_EQ(dest, FSD_BUS_PARTY);
  ASSERT_TRUE(fsd_tesla_verify_checksum(out));
  ASSERT_EQ(ctx->fault_mask, 0U);
  ASSERT_TRUE(fsd_steer_ring_pop(&ctx->steer_ring, &evt));
  ASSERT_EQ(evt.guard_reason, guard);
  return fsd_steering_phys_01deg(out);
}

static int steer_with_guard(FsdHybridContext *ctx, TestBusSim *sim, float speed, float torque, float oem,
                            uint8_t hands_on, uint8_t brake, uint8_t aeb, uint8_t ctrl_type, FsdGuardReason guard) {
  discard_steer_events(ctx);
  FsdCanPacket out;
  int dest;
  sim_feed_healthy_cycle(ctx, sim, speed, ctx->last_out_angle_deg, torque, hands_on, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, aeb, FSD_GEAR_D, brake, oem, ctrl_type, true, &out, &dest);
  return check_steer_output(ctx, &out, dest, guard);
}

static int steer(FsdHybridContext *ctx, TestBusSim *sim, float speed, float torque, float oem) {
  return steer_with_guard(ctx, sim, speed, torque, oem, 1U, 1U, 0U, FSD_STEER_CTRL_FSD, FSD_GUARD_NONE);
}

/* Send only 0x488 so tests can control the RX status seen by the decision. */
static int steer_only(FsdHybridContext *ctx, TestBusSim *sim, float oem, uint8_t ctrl_type, FsdGuardReason guard) {
  discard_steer_events(ctx);
  sim->now_us += 20000U;
  FsdCanPacket out = make_0x488(oem, ctrl_type, true, 0U, sim->cnt_488++ & 0x0FU, sim->now_us);
  const int dest = fsd_hybrid_process_rx_and_fwd(ctx, &out);
  return check_steer_output(ctx, &out, dest, guard);
}

static void test_epas_bounds(void) {
  int32_t angle = 0;
  int32_t delta = 0;
  ASSERT_TRUE(!fsd_black_epas_bounds_01deg(0U, &angle, &delta));
  ASSERT_TRUE(!fsd_black_epas_verify_angle_01deg(0, 0, 0U));
  ASSERT_TRUE(fsd_black_epas_bounds_01deg(10000U, &angle, &delta));
  ASSERT_EQ(angle, 3591);
  ASSERT_EQ(delta, 26);
  ASSERT_TRUE(fsd_black_epas_bounds_01deg(20000U, &angle, &delta));
  ASSERT_EQ(delta, 51);
  ASSERT_TRUE(fsd_black_epas_bounds_01deg(100000U, &angle, &delta));
  ASSERT_EQ(delta, 51);
  for (int sign = -1; sign <= 1; sign += 2) {
    ASSERT_TRUE(fsd_black_epas_verify_angle_01deg(sign * 3591, sign * 3590, 20000U));
    ASSERT_TRUE(!fsd_black_epas_verify_angle_01deg(sign * 3592, sign * 3590, 20000U));
    ASSERT_TRUE(fsd_black_epas_verify_angle_01deg(sign * 26, 0, 10000U));
    ASSERT_TRUE(!fsd_black_epas_verify_angle_01deg(sign * 27, 0, 10000U));
    ASSERT_TRUE(fsd_black_epas_verify_angle_01deg(sign * 51, 0, 20000U));
    ASSERT_TRUE(!fsd_black_epas_verify_angle_01deg(sign * 52, 0, 100000U));
  }
  ASSERT_NEAR(fsd_black_epas_clamp_angle_deg(NAN, 9.0f, 0.0f, 0.0f), 9.0f, 0.0f);
  ASSERT_NEAR(fsd_black_epas_clamp_angle_deg(INFINITY, -9.0f, 0.0f, 0.0f), -9.0f, 0.0f);
  ASSERT_NEAR(fsd_black_epas_clamp_angle_deg(10.0f, INFINITY, 0.0f, 0.0f), 0.0f, 0.0f);
}

static void test_dynamic_rate(const FsdHybridContext *initial, int sign) {
  // dev-sp 270e1a55, flat OEM command, 1.5 Nm, 50 Hz. Angles in CAN tenths.
  const struct { float kph; int at_100ms, at_2s; } cases[] = {
    {0, 125, 1800}, {20, 116, 642}, {40, 62, 172}, {60, 30, 83}, {90, 16, 43}, {120, 11, 29},
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
    FsdHybridContext ctx = *initial;
    TestBusSim sim = {0};
    const float speed = cases[i].kph / 3.6f;
    sim_arm_to_passthrough_at_speed(&ctx, &sim, speed);
    for (int n = 1; n <= 100; n++) {
      const int out = sign * steer(&ctx, &sim, speed, sign * 1.5f, 0.0f);
      if (n == 5) { ASSERT_EQ(out, cases[i].at_100ms); }
      if (n == 100) { ASSERT_EQ(out, cases[i].at_2s); }
    }
  }
}

static void test_release_during_turn(const FsdHybridContext *initial, int sign) {
  for (int turning = 0; turning <= 1; ++turning) {
    FsdHybridContext ctx = *initial;
    TestBusSim sim = {0};
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);
    for (int n = 0; n < 25; ++n) { steer(&ctx, &sim, 25.0f, sign * 1.5f, 0.0f); }
    ASSERT_EQ(ctx.last_tx_angle_01deg, sign * 43);
    for (int n = 1; n <= 20; ++n) {
      const int prev = ctx.last_tx_angle_01deg;
      const int next = steer(&ctx, &sim, 25.0f, 0.0f, sign * turning * n * 0.3f);
      ASSERT_TRUE(abs(next - prev) <= 4);
    }
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(ctx.last_tx_angle_01deg, sign * turning * 60);
  }
}

static void test_oem_resume(const FsdHybridContext *initial, int sign) {
  FsdHybridContext ctx = *initial;
  TestBusSim sim = {0};
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);
  ASSERT_EQ(steer(&ctx, &sim, 25.0f, sign * 1.5f, 0.0f), sign * 3);
  for (int n = 1; n <= 10; n++) {
    const int prev = ctx.last_tx_angle_01deg;
    const int next = steer(&ctx, &sim, 25.0f, 0.0f, sign * (float)n);
    ASSERT_TRUE(abs(next - prev) <= 50);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.last_tx_angle_01deg, sign * 100);
}

static void test_uncapped(const FsdHybridContext *initial, int sign) {
  const struct { float speed; int min_angle_01deg; } cases[] = {
    {0.0f, 800}, {1.0f, 800}, {5.0f, 800}, {16.7f, 300}, {25.0f, 150}, {33.3f, 100},
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    FsdHybridContext ctx = *initial;
    TestBusSim sim = {0};
    sim_arm_to_passthrough_at_speed(&ctx, &sim, cases[i].speed);
    for (int frame = 0; frame < 100; ++frame) {
      const int prev = ctx.last_tx_angle_01deg;
      const int next = steer(&ctx, &sim, cases[i].speed, sign * 4.8f, 0.0f);
      ASSERT_TRUE(abs(next - prev) <= 50);
      ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
      ASSERT_EQ(ctx.coop.limit_flags & 1U, 0U);
    }
    ASSERT_TRUE(sign * ctx.last_tx_angle_01deg > cases[i].min_angle_01deg);
  }
}

static void test_epas_saturation(const FsdHybridContext *initial, int sign) {
  FsdHybridContext ctx = *initial;
  TestBusSim sim = {0};
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 5.0f);
  ASSERT_EQ(steer(&ctx, &sim, 5.0f, sign * 4.8f, 0.0f), sign * 50);
  ASSERT_TRUE((ctx.coop.limit_flags & 2U) != 0U);
  ASSERT_NEAR(ctx.coop.angle_override_deg, sign * 5.0f, 0.001f);
  sim.now_us -= 10000U;
  ASSERT_EQ(steer(&ctx, &sim, 5.0f, sign * 4.8f, 0.0f), sign * 75);
  ASSERT_TRUE((ctx.coop.limit_flags & 4U) != 0U);
  ASSERT_NEAR(ctx.coop.angle_override_deg, sign * 7.5f, 0.001f);

  ctx = *initial;
  sim = (TestBusSim){0};
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 5.0f);
  ASSERT_EQ(steer(&ctx, &sim, 5.0f, 0.0f, sign * 356.0f), sign * 3560);
  for (int frame = 0; frame < 30; ++frame) {
    ASSERT_EQ(steer(&ctx, &sim, 5.0f, sign * 4.8f, sign * 356.0f), sign * 3590);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    ASSERT_TRUE((ctx.coop.limit_flags & 2U) != 0U);
    ASSERT_NEAR(ctx.coop.angle_override_deg, sign * 3.0f, 0.001f);
  }
  FsdSteeringControlMsg sc = {.logical_ctrl_type = FSD_STEER_CTRL_FSD, .angle_deg = sign * 359.0f};
  ASSERT_EQ(fsd_hybrid_guard_check(&ctx, &sc, sim.now_us), FSD_GUARD_NONE);
  sc.angle_deg = sign * 359.1f;
  ASSERT_EQ(fsd_hybrid_guard_check(&ctx, &sc, sim.now_us), FSD_GUARD_HIGH_G);
  sc.angle_deg = NAN;
  ASSERT_EQ(fsd_hybrid_guard_check(&ctx, &sc, sim.now_us), FSD_GUARD_HIGH_G);
}

static void test_high_g_intervention(const FsdHybridContext *initial, int sign) {
  FsdHybridContext ctx = *initial;
  TestBusSim sim = {0};
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 25.0f);
  ASSERT_EQ(steer(&ctx, &sim, 25.0f, 0.0f, sign * 25.0f), sign * 250);
  const uint32_t start = sim.now_us;
  for (int frame = 0; frame < 750; ++frame) {
    const int prev = ctx.last_tx_angle_01deg;
    const float oem = 25.0f + 0.3f * (float)(frame < 20 ? frame : 20);
    const int next = steer(&ctx, &sim, 25.0f, -sign * 2.0f, sign * oem);
    ASSERT_TRUE(sign * next < fsd_deg_to_01deg(oem));
    ASSERT_TRUE(abs(next - prev) <= 50);
    if ((frame % 5) == 0) {
      fsd_hybrid_tick_10hz(&ctx, sim.now_us, true, 13800U);
    }
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    ASSERT_TRUE(!ctx.force_return_latch);
  }
  ASSERT_EQ(fsd_elapsed_us(sim.now_us, start), 15000000U);
}

static void test_rolling_release(const FsdHybridContext *initial, int sign) {
  FsdHybridContext ctx = *initial;
  TestBusSim sim = {0};
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 2.0f);
  for (int frame = 0; frame < 3; ++frame) {
    steer(&ctx, &sim, 2.0f, sign * 1.5f, 0.0f);
  }
  for (int frame = 50; frame >= 0; --frame) {
    const int prev = sign * ctx.last_tx_angle_01deg;
    const int next = sign * steer(&ctx, &sim, frame * 0.04f, 0.0f, 0.0f);
    const int max_step = frame <= 2 ? 6 : 2;
    ASSERT_TRUE(next > 0 && next <= prev && prev - next <= max_step);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);
  }
  ASSERT_NEAR(ctx.last_di_speed.speed_mps, 0.0f, 0.001f);
  for (int frame = 0; frame < 200 && ctx.state == HYBRID_STATE_COOP_RETURNING; ++frame) {
    const int prev = sign * ctx.last_tx_angle_01deg;
    const int next = sign * steer(&ctx, &sim, 0.0f, 0.0f, 0.0f);
    ASSERT_TRUE(next >= 0 && next < prev && prev - next <= 7);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.last_tx_angle_01deg, 0);
}

static void test_standstill(const FsdHybridContext *initial, int sign) {
  FsdHybridContext ctx = *initial;
  TestBusSim sim = {0};
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 0.0f);
  /* At zero speed the offset grows 2.5 deg/frame under 1.5 Nm all the way to 180 deg. */
  for (int frame = 1; frame <= 72; ++frame) {
    ASSERT_EQ(steer(&ctx, &sim, 0.0f, sign * 1.5f, 0.0f), sign * frame * 25);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
  }
  ASSERT_EQ(steer(&ctx, &sim, 0.0f, sign * 1.5f, 0.0f), sign * 1800);
  int frames = 0;
  for (; frames < 310 && ctx.state != HYBRID_STATE_PASSTHROUGH; ++frames) {
    const int prev = sign * ctx.last_tx_angle_01deg;
    const int next = sign * steer(&ctx, &sim, 0.0f, 0.0f, 0.0f);
    ASSERT_TRUE(next >= 0);
    ASSERT_EQ(prev - next, prev >= 6 ? 6 : prev);
  }
  ASSERT_EQ(frames, 300);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.last_tx_angle_01deg, 0);
}

static void build_override(FsdHybridContext *ctx, TestBusSim *sim, float speed, int sign) {
  sim_arm_to_passthrough_at_speed(ctx, sim, speed);
  for (int frame = 0; frame < 40; ++frame) {
    steer(ctx, sim, speed, sign * 4.8f, 0.0f);
    ASSERT_EQ(ctx->state, HYBRID_STATE_COOP_ACTIVE);
  }
  steer(ctx, sim, speed, sign * 5.0f, 0.0f);
  ASSERT_EQ(ctx->state, HYBRID_STATE_COOP_ACTIVE);
  ASSERT_TRUE(!ctx->disengage_reentry_latch);
  ASSERT_TRUE(sign * ctx->last_tx_angle_01deg > (speed < 10.0f ? 400 : 150));
}

static void check_guard_step(FsdHybridContext *ctx, int prev, int next, int orig, bool latch) {
  ASSERT_TRUE(abs(next - prev) <= 50);
  ASSERT_EQ(next, prev + fsd_clampi(orig - prev, -50, 50));
  ASSERT_EQ(ctx->state, next == orig ? HYBRID_STATE_PASSTHROUGH : HYBRID_STATE_COOP_RETURNING);
  ASSERT_EQ(ctx->last_0x488_modified, next != orig);
  ASSERT_EQ(ctx->disengage_reentry_latch, latch);
  ASSERT_NEAR(ctx->coop.out_angle_last_deg, 0.1f * (float)next, 0.001f);
  ASSERT_NEAR(ctx->coop.fsd_angle_last_deg, 0.1f * (float)orig, 0.001f);
  ASSERT_NEAR(ctx->coop.angle_override_deg, 0.1f * (float)(next - orig), 0.001f);
}

static void test_emergency_guards(const FsdHybridContext *initial, int sign, float speed) {
  const struct {
    float torque;
    uint8_t hands_on, brake, aeb, type;
    FsdGuardReason guard;
    bool latch;
  } cases[] = {
    {4.8f, 1U, 2U, 0U, FSD_STEER_CTRL_FSD, FSD_GUARD_BRAKE, true},
    {4.8f, 3U, 1U, 0U, FSD_STEER_CTRL_FSD, FSD_GUARD_DRIVER_OVERRIDE, true},
    {5.05f, 1U, 1U, 0U, FSD_STEER_CTRL_FSD, FSD_GUARD_DRIVER_OVERRIDE, true},
    {4.8f, 1U, 1U, 0U, FSD_STEER_CTRL_EMERGENCY_LANE_KEEP, FSD_GUARD_ELK, false},
    {4.8f, 1U, 1U, 1U, FSD_STEER_CTRL_FSD, FSD_GUARD_AEB, false},
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    FsdHybridContext ctx = *initial;
    TestBusSim sim = {0};
    build_override(&ctx, &sim, speed, sign);
    for (int frame = 0; frame < 80 && ctx.state != HYBRID_STATE_PASSTHROUGH; ++frame) {
      const int prev = ctx.last_tx_angle_01deg;
      const int next = steer_with_guard(&ctx, &sim, speed, sign * cases[i].torque, 1.0f,
                                         cases[i].hands_on, cases[i].brake, cases[i].aeb, cases[i].type, cases[i].guard);
      check_guard_step(&ctx, prev, next, 10, cases[i].latch);
    }
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(ctx.last_tx_angle_01deg, 10);
    if (cases[i].latch) {
      ASSERT_EQ(steer_with_guard(&ctx, &sim, speed, sign * 1.5f, 1.0f,
                                 1U, 1U, 0U, FSD_STEER_CTRL_FSD, FSD_GUARD_REENTRY_LATCH), 10);
      ASSERT_TRUE(ctx.disengage_reentry_latch);
      ASSERT_EQ(steer(&ctx, &sim, speed, sign * 0.4f, 1.0f), 10);
      ASSERT_TRUE(!ctx.disengage_reentry_latch);
      ASSERT_TRUE(steer(&ctx, &sim, speed, sign * 1.5f, 1.0f) != 10);
      ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    }
  }
}

static void test_stale_guard(const FsdHybridContext *initial, int sign, float speed) {
  FsdHybridContext ctx = *initial;
  TestBusSim sim = {0};
  build_override(&ctx, &sim, speed, sign);
  FsdCanPacket invalid_epas = make_0x370(0.0f, sign * 4.8f, 1U, FSD_EAC_ACTIVE, 0U, false, false,
                                         sim.cnt_370++ & 0x0FU, sim.now_us);
  fsd_hybrid_on_rx(&ctx, &invalid_epas);
  for (int frame = 0; frame < 80 && ctx.state != HYBRID_STATE_PASSTHROUGH; ++frame) {
    const int prev = ctx.last_tx_angle_01deg;
    const int next = steer_only(&ctx, &sim, 0.0f, FSD_STEER_CTRL_FSD, FSD_GUARD_RX_STALE);
    check_guard_step(&ctx, prev, next, 0, true);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(steer_with_guard(&ctx, &sim, speed, sign * 1.5f, 0.0f, 1U, 1U, 0U,
                             FSD_STEER_CTRL_FSD, FSD_GUARD_REENTRY_LATCH), 0);
  ASSERT_TRUE(ctx.disengage_reentry_latch);
  steer(&ctx, &sim, speed, 0.0f, 0.0f);
  ASSERT_TRUE(!ctx.disengage_reentry_latch);
}

static void test_transient_guard_and_oem_jump(const FsdHybridContext *initial) {
  FsdHybridContext ctx = *initial;
  TestBusSim sim = {0};
  build_override(&ctx, &sim, 5.0f, 1);
  const float offset = ctx.coop.angle_override_deg;
  const float last_out = ctx.coop.out_angle_last_deg;
  FsdCanPacket aeb = make_0x2b9(90.0f, 4U, 1U, -0.5f, 0.5f, sim.cnt_2b9++ & 0x07U, sim.now_us);
  fsd_hybrid_on_rx(&ctx, &aeb);
  ASSERT_EQ(ctx.pending_exit_guard, FSD_GUARD_AEB);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);
  ASSERT_TRUE(ctx.force_return_latch);
  ASSERT_NEAR(ctx.coop.angle_override_deg, offset, 0.0f);
  ASSERT_NEAR(ctx.coop.out_angle_last_deg, last_out, 0.0f);
  const int first = steer_with_guard(&ctx, &sim, 5.0f, 4.8f, 0.0f, 1U, 1U, 0U,
                                     FSD_STEER_CTRL_FSD, FSD_GUARD_AEB);
  check_guard_step(&ctx, fsd_deg_to_01deg(last_out), first, 0, false);
  for (int frame = 0; frame < 80 && ctx.state != HYBRID_STATE_PASSTHROUGH; ++frame) {
    const int prev = ctx.last_tx_angle_01deg;
    const int next = steer_with_guard(&ctx, &sim, 5.0f, 4.8f, -25.0f, 1U, 1U, 0U,
                                      FSD_STEER_CTRL_FSD, FSD_GUARD_AEB);
    check_guard_step(&ctx, prev, next, -250, false);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.last_tx_angle_01deg, -250);
  ASSERT_EQ(ctx.pending_exit_guard, FSD_GUARD_NONE);
}

static void test_vehicle_guards(const FsdHybridContext *initial) {
  FsdHybridContext active = *initial;
  TestBusSim active_sim = {0};
  build_override(&active, &active_sim, 5.0f, 1);
  FsdHybridContext ctx = active;
  TestBusSim sim = active_sim;
  FsdCanPacket autopark = make_0x2b9(90.0f, 5U, 0U, -0.5f, 0.5f, sim.cnt_2b9++ & 0x07U, sim.now_us);
  fsd_hybrid_on_rx(&ctx, &autopark);
  ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);
  ASSERT_EQ(steer_only(&ctx, &sim, 0.0f, FSD_STEER_CTRL_FSD, FSD_GUARD_AUTOPARK), 0);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);

  ctx = active;
  sim = active_sim;
  FsdCanPacket idle = make_0x286(1U, 0U, sim.cnt_286++ & 0x0FU, sim.now_us);
  FsdCanPacket summon = make_0x286(1U, 3U, sim.cnt_286++ & 0x0FU, sim.now_us);
  fsd_hybrid_on_rx(&ctx, &idle);
  fsd_hybrid_on_rx(&ctx, &summon);
  ASSERT_EQ(steer_only(&ctx, &sim, 0.0f, FSD_STEER_CTRL_FSD, FSD_GUARD_SUMMON), 0);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);

  ctx = active;
  sim = active_sim;
  FsdCanPacket reverse = make_0x118(FSD_GEAR_R, sim.cnt_118++ & 0x0FU, sim.now_us);
  fsd_hybrid_on_rx(&ctx, &reverse);
  const int reverse_out = steer_only(&ctx, &sim, 0.0f, FSD_STEER_CTRL_FSD, FSD_GUARD_CTRL_INELIGIBLE);
  check_guard_step(&ctx, active.last_tx_angle_01deg, reverse_out, 0, false);
  ASSERT_EQ(steer_only(&ctx, &sim, 0.0f, FSD_STEER_CTRL_NONE, FSD_GUARD_CTRL_INELIGIBLE), 0);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);

  ctx = active;
  sim = active_sim;
  FsdCanPacket inactive = make_0x370(0.0f, 1.5f, 1U, FSD_EAC_AVAILABLE, 0U, false, true,
                                     sim.cnt_370++ & 0x0FU, sim.now_us);
  fsd_hybrid_on_rx(&ctx, &inactive);
  ASSERT_EQ(steer_only(&ctx, &sim, 0.0f, FSD_STEER_CTRL_FSD, FSD_GUARD_EPAS_INACTIVE), 0);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);

  /* EPAS going inactive during a brake handoff overrides the still-present brake guard. */
  ctx = active;
  sim = active_sim;
  const int brake_out = steer_with_guard(&ctx, &sim, 5.0f, 1.5f, 0.0f, 1U, 2U, 0U,
                                         FSD_STEER_CTRL_FSD, FSD_GUARD_BRAKE);
  check_guard_step(&ctx, active.last_tx_angle_01deg, brake_out, 0, true);
  inactive = make_0x370(0.0f, 1.5f, 1U, FSD_EAC_AVAILABLE, 0U, false, true,
                        sim.cnt_370++ & 0x0FU, sim.now_us);
  fsd_hybrid_on_rx(&ctx, &inactive);
  ASSERT_EQ(steer_only(&ctx, &sim, 0.0f, FSD_STEER_CTRL_FSD, FSD_GUARD_BRAKE), 0);
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(!ctx.last_0x488_modified);
  ASSERT_TRUE(ctx.disengage_reentry_latch);
}

int main(void) {
  FsdFw fw;
  const FsdFwHal hal = {.can_mirror = mirror, .cancel_vehicle = cancel};
  fsd_fw_init(&fw, &hal, FSD_FW_HW_TYPE_BLACK);
  ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
  ASSERT_EQ(fw.ctx.cfg.enabled, 1);
  ASSERT_EQ(fw.ctx.cfg.nag_mode, FSD_NAG_MODE_SL);
  ASSERT_EQ(fw.assist_flags, 3);
  ASSERT_EQ(fw.lamp_style.day_pct, 40U);
  ASSERT_EQ(fw.lamp_style.night_pct, 10U);
  const uint8_t profile[][2] = {{30, 50}, {40, 60}, {50, 70}, {60, 80}, {70, 85}, {80, 80}, {90, 100}};
  for (unsigned i = 0; i < sizeof(profile) / sizeof(profile[0]); ++i) {
    fw.ctx.last_das_status.fused_speed_limit_kph = profile[i][0];
    ASSERT_EQ(fsd_fw_speed_target(&fw), profile[i][1]);
  }
  ASSERT_EQ(sizeof(FsdHybridConfig), 96U);
  ASSERT_NEAR(fw.ctx.cfg.disengage_torque_nm, 5.0f, 0.0f);
  ASSERT_NEAR(fw.ctx.cfg.override_cap_deg[1], 12.0f, 0.0f);
  test_epas_bounds();
  for (int sign = -1; sign <= 1; sign += 2) {
    for (int direction = -1; direction <= 1; direction += 2) {
      FsdHybridContext entry = fw.ctx;
      TestBusSim sim_entry = {0};
      sim_arm_to_passthrough_at_speed(&entry, &sim_entry, 5.0f);
      const int out = steer(&entry, &sim_entry, 5.0f, sign * 1.5f, sign * direction * 1.0f);
      ASSERT_EQ(sign * out, direction > 0 ? 25 : 20);
    }
    FsdHybridContext ctx = fw.ctx;
    TestBusSim drive = {0};
    sim_arm_to_passthrough_at_speed(&ctx, &drive, 5.0f);
    ASSERT_EQ(sign * steer(&ctx, &drive, 5.0f, sign * 1.5f, 0.0f), 25);
    for (int i = 1; i < 10; ++i) { steer(&ctx, &drive, 5.0f, sign * 1.5f, 0.0f); }
    for (int i = 0; i < 400 && ctx.coop.angle_override_deg != 0.0f; ++i) {
      const int prev = sign * ctx.last_tx_angle_01deg;
      const int next = sign * steer(&ctx, &drive, 5.0f, sign * 0.45f, 0.0f);
      ASSERT_TRUE(next >= 0 && next <= prev && prev - next <= 8);
    }
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    ASSERT_EQ(ctx.last_tx_angle_01deg, 0);
    ASSERT_TRUE(ctx.coop.angle_override_deg == 0.0f);
    test_dynamic_rate(&fw.ctx, sign);
    test_release_during_turn(&fw.ctx, sign);
    test_oem_resume(&fw.ctx, sign);
    test_uncapped(&fw.ctx, sign);
    test_epas_saturation(&fw.ctx, sign);
    test_high_g_intervention(&fw.ctx, sign);
    test_rolling_release(&fw.ctx, sign);
    test_standstill(&fw.ctx, sign);
    test_emergency_guards(&fw.ctx, sign, 5.0f);
    test_emergency_guards(&fw.ctx, sign, 16.7f);
    test_stale_guard(&fw.ctx, sign, 5.0f);
    test_stale_guard(&fw.ctx, sign, 16.7f);
  }
  test_transient_guard_and_oem_jump(&fw.ctx);
  test_vehicle_guards(&fw.ctx);

  TestBusSim sim = {0};
  sim_arm_to_passthrough_at_speed(&fw.ctx, &sim, 12.0f);
  const float torque[] = {0.45f, 1.5f, 1.5f, 0.45f};
  for (unsigned i = 0; i < 4; ++i) {
    sim_feed_healthy_cycle(&fw.ctx, &sim, 12.0f, 0.0f, torque[i], 1U, FSD_EAC_ACTIVE,
                           FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, 0.0f, FSD_STEER_CTRL_FSD, true, NULL, NULL);
    ASSERT_EQ(fw.ctx.state, i ? HYBRID_STATE_COOP_ACTIVE : HYBRID_STATE_PASSTHROUGH);
  }
  fw.can_ready = true;
  fw.harness_status = 1U;
  fw.vehicle_active = true;
  CANPacket_t rx = {.addr = 0x3DFU, .bus = FSD_BUS_VEHICLE, .data_len_code = 8U};
  const uint8_t points[] = {3, 3, 0, 0, 3, 4, 3, 0, 3, 4, 5, 4, 3, 0, 5, 0};
  for (unsigned i = 0; i < sizeof(points); ++i) {
    rx.data[3] = points[i];
    fsd_fw_on_can_rx(&fw, &rx, sim.now_us += 500000U);
    ASSERT_EQ(fw.ctx.cfg.enabled, i < 2 || i == 15);
    ASSERT_EQ(fw.assist_flags, i < 7 || i == 15 ? 3 : i < 13 ? 1 : 0);
    ASSERT_EQ(fw.ctx.cfg.nag_mode, i == 13 || i == 14 ? FSD_NAG_MODE_OFF : FSD_NAG_MODE_SL);
    ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
    if (i == 2) {
      ASSERT_EQ(fw.ctx.state, HYBRID_STATE_COOP_RETURNING);
      ASSERT_TRUE(fw.ctx.force_return_latch);
      const int start = fw.ctx.last_tx_angle_01deg;
      ASSERT_TRUE(start > 0);
      const int first = steer_with_guard(&fw.ctx, &sim, 12.0f, 1.5f, 0.0f, 1U, 1U, 0U,
                                         FSD_STEER_CTRL_FSD, FSD_GUARD_FORCE_RETURN);
      ASSERT_TRUE(first > 0 && first < start);
      for (int frame = 0; frame < 200 && fw.ctx.state == HYBRID_STATE_COOP_RETURNING; ++frame) {
        const int prev = fw.ctx.last_tx_angle_01deg;
        const int next = steer_with_guard(&fw.ctx, &sim, 12.0f, 1.5f, 0.0f, 1U, 1U, 0U,
                                          FSD_STEER_CTRL_FSD, FSD_GUARD_FORCE_RETURN);
        ASSERT_TRUE(next >= 0 && next <= prev && prev - next <= 50);
      }
      ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
      ASSERT_EQ(fw.ctx.last_tx_angle_01deg, 0);
    }
  }
  ASSERT_EQ(cancellations, 3);
  rx.data[3] = 5U;
  fsd_fw_on_can_rx(&fw, &rx, sim.now_us);
  rx.data[3] = 0U;
  fsd_fw_on_can_rx(&fw, &rx, sim.now_us += 2000000U);
  ASSERT_EQ(fw.assist_flags, 3);
  ASSERT_EQ(fw.lamp_style.day_pct, 40U);
  ASSERT_EQ(fw.lamp_style.night_pct, 10U);
  puts("test_black_panda: OK");
}
