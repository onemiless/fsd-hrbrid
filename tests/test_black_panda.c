#define FSD_BLACK_PANDA 1
#define FSD_ALLOW_M3_COOP 1
#define FSD_DEFAULT_COOP_ENABLED 1
#include "tests/test_helpers.h"
#include "firmware/app/hybrid_bridge.h"

static bool mirror(const CANPacket_t *rx) { return rx->addr == 0x3DFU; }
static unsigned cancellations;
static bool cancel(void) { cancellations++; return true; }

static int steer_with_guard(FsdHybridContext *ctx, TestBusSim *sim, float speed, float torque, float oem,
                            uint8_t hands_on, uint8_t brake, uint8_t aeb, uint8_t ctrl_type, FsdGuardReason guard) {
  FsdSteerEventV1 evt;
  while (fsd_steer_ring_pop(&ctx->steer_ring, &evt)) {}
  FsdCanPacket out;
  int dest;
  sim_feed_healthy_cycle(ctx, sim, speed, ctx->last_out_angle_deg, torque, hands_on, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, aeb, FSD_GEAR_D, brake, oem, ctrl_type, true, &out, &dest);
  ASSERT_EQ(dest, FSD_BUS_PARTY);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&out));
  ASSERT_EQ(ctx->fault_mask, 0U);
  ASSERT_TRUE(fsd_steer_ring_pop(&ctx->steer_ring, &evt));
  ASSERT_EQ(evt.guard_reason, guard);
  return fsd_steering_phys_01deg(&out);
}

static int steer(FsdHybridContext *ctx, TestBusSim *sim, float speed, float torque, float oem) {
  return steer_with_guard(ctx, sim, speed, torque, oem, 1U, 1U, 0U, FSD_STEER_CTRL_FSD, FSD_GUARD_NONE);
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
  ASSERT_NEAR(fsd_black_epas_clamp_angle_deg(NAN, 9.0f), 9.0f, 0.0f);
  ASSERT_NEAR(fsd_black_epas_clamp_angle_deg(INFINITY, -9.0f), -9.0f, 0.0f);
  ASSERT_NEAR(fsd_black_epas_clamp_angle_deg(10.0f, INFINITY), 0.0f, 0.0f);
}

static void test_uncapped(const FsdHybridContext *initial, int sign) {
  const struct { float speed; int min_angle_01deg; } cases[] = {
    {0.0f, 800}, {1.0f, 800}, {5.0f, 800}, {16.7f, 300}, {25.0f, 150}, {33.3f, 100},
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    FsdHybridContext ctx = *initial;
    TestBusSim sim = {0};
    sim_arm_to_passthrough_at_speed(&ctx, &sim, cases[i].speed);
    for (int frame = 0; frame < 30; ++frame) {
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
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 33.3f);
  ASSERT_EQ(steer(&ctx, &sim, 33.3f, sign * 4.8f, 0.0f), sign * 50);
  ASSERT_TRUE((ctx.coop.limit_flags & 2U) != 0U);
  ASSERT_NEAR(ctx.coop.angle_override_deg, sign * 5.0f, 0.001f);
  sim.now_us -= 10000U;
  ASSERT_EQ(steer(&ctx, &sim, 33.3f, sign * 4.8f, 0.0f), sign * 75);
  ASSERT_TRUE((ctx.coop.limit_flags & 4U) != 0U);
  ASSERT_NEAR(ctx.coop.angle_override_deg, sign * 7.5f, 0.001f);

  ctx = *initial;
  sim = (TestBusSim){0};
  sim_arm_to_passthrough_at_speed(&ctx, &sim, 33.3f);
  ASSERT_EQ(steer(&ctx, &sim, 33.3f, 0.0f, sign * 356.0f), sign * 3560);
  for (int frame = 0; frame < 30; ++frame) {
    ASSERT_EQ(steer(&ctx, &sim, 33.3f, sign * 4.8f, sign * 356.0f), sign * 3590);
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
    ASSERT_TRUE(next > 0 && next <= prev && prev - next <= 2);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_RETURNING);
  }
  ASSERT_NEAR(ctx.last_di_speed.speed_mps, 0.0f, 0.001f);
  for (int frame = 0; frame < 200 && ctx.state == HYBRID_STATE_COOP_RETURNING; ++frame) {
    const int prev = sign * ctx.last_tx_angle_01deg;
    const int next = sign * steer(&ctx, &sim, 0.0f, 0.0f, 0.0f);
    ASSERT_TRUE(next >= 0 && next <= prev && prev - next <= 2);
  }
  ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(ctx.last_tx_angle_01deg, 0);
}

static void test_emergency_guards(const FsdHybridContext *initial, int sign) {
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
    sim_arm_to_passthrough_at_speed(&ctx, &sim, 5.0f);
    ASSERT_EQ(steer(&ctx, &sim, 5.0f, sign * 4.8f, 0.0f), sign * 50);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    steer(&ctx, &sim, 5.0f, sign * 5.0f, 0.0f);
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    ASSERT_TRUE(!ctx.disengage_reentry_latch);
    ASSERT_EQ(steer_with_guard(&ctx, &sim, 5.0f, sign * cases[i].torque, 1.0f,
                              cases[i].hands_on, cases[i].brake, cases[i].aeb, cases[i].type, cases[i].guard), 10);
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    ASSERT_EQ(ctx.disengage_reentry_latch, cases[i].latch);
  }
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
    test_uncapped(&fw.ctx, sign);
    test_epas_saturation(&fw.ctx, sign);
    test_high_g_intervention(&fw.ctx, sign);
    test_rolling_release(&fw.ctx, sign);
    test_emergency_guards(&fw.ctx, sign);
  }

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
