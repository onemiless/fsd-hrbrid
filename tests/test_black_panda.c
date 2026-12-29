#define FSD_BLACK_PANDA 1
#define FSD_ALLOW_M3_COOP 1
#define FSD_DEFAULT_COOP_ENABLED 1
#include "tests/test_helpers.h"
#include "firmware/app/hybrid_bridge.h"

static bool mirror(const CANPacket_t *rx) { return rx->addr == 0x3DFU; }
static unsigned cancellations;
static bool cancel(void) { cancellations++; return true; }

static int steer(FsdHybridContext *ctx, TestBusSim *sim, float speed, float torque, float oem) {
  FsdCanPacket out;
  int dest;
  sim_feed_healthy_cycle(ctx, sim, speed, ctx->last_out_angle_deg, torque, 1U, FSD_EAC_ACTIVE,
                         FSD_AP_ACTIVE_FSD, 2U, 4U, 0U, FSD_GEAR_D, 1U, oem, FSD_STEER_CTRL_FSD, true, &out, &dest);
  ASSERT_EQ(dest, FSD_BUS_PARTY);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&out));
  ASSERT_EQ(ctx->fault_mask, 0U);
  return fsd_steering_phys_01deg(&out);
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
  ASSERT_NEAR(fw.ctx.cfg.override_cap_deg[1], 13.2f, 0.001f);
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
    ASSERT_EQ(sign * ctx.last_tx_angle_01deg, 145);
    for (int i = 0; i < 30; ++i) {
      const int prev = sign * ctx.last_tx_angle_01deg;
      const int next = sign * steer(&ctx, &drive, 5.0f, sign * 0.45f, 0.0f);
      ASSERT_TRUE(next >= 0 && next <= prev && prev - next <= 10);
    }
    ASSERT_EQ(ctx.state, HYBRID_STATE_COOP_ACTIVE);
    ASSERT_EQ(ctx.last_tx_angle_01deg, 0);
    ASSERT_TRUE(ctx.coop.angle_override_deg == 0.0f);
    for (int i = 0; i < 60; ++i) { steer(&ctx, &drive, 5.0f, sign * 2.5f, 0.0f); }
    ASSERT_EQ(steer(&ctx, &drive, 5.0f, sign * 4.5f, 1.0f), 10);
    ASSERT_TRUE(ctx.disengage_reentry_latch);

    ctx = fw.ctx;
    drive = (TestBusSim){0};
    sim_arm_to_passthrough_at_speed(&ctx, &drive, 2.0f);
    for (int i = 0; i < 60; ++i) { steer(&ctx, &drive, 2.0f, sign * 2.0f, 0.0f); }
    for (int i = 50; i >= 0; --i) {
      const int prev = ctx.last_tx_angle_01deg;
      ASSERT_TRUE(abs(steer(&ctx, &drive, i * 0.04f, 0.0f, 0.0f) - prev) <= 10);
    }
    ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);

    // A steady 0.3°/frame turn, then the same trend encoded as alternating 0.4°/0.2°.
    for (int jitter = 0; jitter <= 1; ++jitter) {
      ctx = fw.ctx;
      drive = (TestBusSim){0};
      sim_arm_to_passthrough_at_speed(&ctx, &drive, 20.0f);
      for (int i = 0; i < 60; ++i) { steer(&ctx, &drive, 20.0f, -sign * 2.0f, 0.0f); }
      ASSERT_EQ(sign * ctx.last_tx_angle_01deg, -75);
      for (int i = 1; i <= 80; ++i) {
        const int prev = ctx.last_tx_angle_01deg;
        const float oem = sign * (3 * i + jitter * (i % 2)) * 0.1f;
        const int next = steer(&ctx, &drive, 20.0f, -sign * 2.0f, oem);
        ASSERT_TRUE(abs(next - prev) <= 4);
      }
      ASSERT_EQ(sign * ctx.last_tx_angle_01deg, 240);
      ASSERT_EQ(ctx.state, HYBRID_STATE_PASSTHROUGH);
    }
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
    if (i == 2) { ASSERT_EQ(fw.ctx.state, HYBRID_STATE_COOP_RETURNING); }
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
