#define FSD_BLACK_PANDA 1
#define FSD_ALLOW_M3_COOP 1
#define FSD_DEFAULT_COOP_ENABLED 1
#include "tests/test_helpers.h"
#include "firmware/app/hybrid_bridge.h"

static bool mirror(const CANPacket_t *rx) { return rx->addr == 0x3DFU; }
static unsigned cancellations;
static bool cancel(void) { cancellations++; return true; }

int main(void) {
  FsdFw fw;
  const FsdFwHal hal = {.can_mirror = mirror, .cancel_vehicle = cancel};
  fsd_fw_init(&fw, &hal, FSD_FW_HW_TYPE_BLACK);
  ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
  ASSERT_EQ(fw.ctx.cfg.enabled, 1);
  ASSERT_EQ(fw.ctx.cfg.nag_mode, FSD_NAG_MODE_SL);
  ASSERT_EQ(fw.assist_flags, 3);
  fw.ctx.last_das_status.fused_speed_limit_kph = 80;
  ASSERT_EQ(fsd_fw_speed_target(&fw), 80);
  ASSERT_NEAR(fw.ctx.cfg.override_cap_deg[0], 16.5f, 0.001f);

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
  puts("test_black_panda: OK");
}
