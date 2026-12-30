#include "tests/test_helpers.h"
#include "firmware/app/speed_wheel.h"

static FsdHybridContext ctx;
static FsdCanPacket idle = {.bus=1U, .addr=0x3C2U, .len=8U, .data={0x29U,0x55U,0,0,0,0,0,0x80U}};
static FsdCanPacket other = {.bus=1U, .addr=0x123U, .len=8U};
static FsdCanPacket out;

static bool sample(FsdSpeedWheel *w, FsdCanPacket rx, uint32_t now, uint8_t target) {
  rx.ts_us = ctx.gear_last_ts_us = now;
  for (unsigned i = 0; i < FSD_RX_SLOT_COUNT; ++i) {
    ctx.safety.slots[i].last_ts_us = now;
  }
  return fsd_speed_wheel(w, &ctx, &rx, target, false, &out);
}

int main(void) {
  fsd_safety_init(&ctx.safety);
  for (unsigned i = 0; i < FSD_RX_SLOT_COUNT; ++i) {
    ctx.safety.slots[i].seen = true;
    ctx.safety.slots[i].valid_samples = ctx.safety.slots[i].min_samples;
  }
  for (unsigned i = 0; i < FSD_RX_SLOT_COUNT; ++i) {
    FsdRxSlot *slot = &ctx.safety.slots[i];
    slot->last_ts_us = 0U - slot->coop_fresh_us;
    ASSERT_TRUE(fsd_safety_coop_fresh(&ctx.safety, 0U));
    slot->last_ts_us--;
    ASSERT_TRUE(!fsd_safety_coop_fresh(&ctx.safety, 0U));
    slot->last_ts_us = 0U;
    slot->seen = false;
    ASSERT_TRUE(!fsd_safety_coop_fresh(&ctx.safety, 0U));
    slot->seen = true;
  }
  ctx.safety.speed_mismatch = true;
  ASSERT_TRUE(!fsd_safety_coop_fresh(&ctx.safety, 0U));
  ctx.safety.speed_mismatch = false;
  ctx.state = HYBRID_STATE_PASSTHROUGH;
  ctx.harness_ready = ctx.ignition_drive = ctx.intercept_settled = ctx.gear_fresh = true;
  ctx.last_di_sys.gear = FSD_GEAR_D;
  ctx.last_di_sys.accel_pedal_valid = true;
  ctx.last_das_status.autopilot_state = FSD_AP_ACTIVE_FSD;
  ctx.last_das_status.fused_speed_limit_kph = 30;
  FsdCanPacket di = {.addr=FSD_CAN_ID_DI_STATE, .len=8U, .data={0,0x20,30,1}};
  ASSERT_TRUE(fsd_decode_di_state(&di, &ctx.last_di_state));
  ASSERT_EQ(ctx.last_di_state.digital_speed_half, 60);
  FsdSpeedWheel w = {0};
  ASSERT_TRUE(!sample(&w, other, 0, 35));
  ASSERT_TRUE(!sample(&w, idle, 100, 35));
  ASSERT_TRUE(!sample(&w, idle, 480100, 35));
  ASSERT_TRUE(!sample(&w, other, 500099, 35));
  ASSERT_TRUE(sample(&w, other, 500100, 35));
  ASSERT_EQ(out.addr, 0x3C2U);
  ASSERT_EQ(out.bus, 1U);
  ASSERT_EQ(out.data[3], 5U);
  out.data[3] = idle.data[3];
  ASSERT_EQ(memcmp(idle.data, out.data, 8), 0);
  ASSERT_TRUE(!sample(&w, idle, 1000100, 35));
  ctx.last_di_state.digital_speed_half = 70;
  ASSERT_TRUE(!sample(&w, idle, 1000200, 35));
  ASSERT_TRUE(!w.blocked && !w.pending);
  ASSERT_TRUE(!sample(&w, idle, 1000300, 40));
  ASSERT_TRUE(sample(&w, idle, 1500300, 40));
  ASSERT_TRUE(!sample(&w, idle, 2700299, 40));
  other.ts_us = 2700300U;
  ASSERT_TRUE(!fsd_speed_wheel(&w, &ctx, &other, 40, false, &out));
  ASSERT_TRUE(!w.blocked);
  ASSERT_TRUE(sample(&w, idle, 2800300, 40));
  ASSERT_EQ(out.data[3], 5U);
  ctx.last_di_state.digital_speed_half = 80U;
  ASSERT_TRUE(!sample(&w, idle, 5000000, 35));
  ctx.last_di_state.cruise_state = 0;
  ASSERT_TRUE(!sample(&w, idle, 5050000, 0));
  ASSERT_TRUE(!w.blocked);
  ctx.last_di_state.cruise_state = 1;
  ASSERT_TRUE(!sample(&w, idle, 5100000, 0));
  ASSERT_TRUE(!w.blocked);
  ctx.last_di_state.cruise_state = 2;
  ctx.last_di_state.digital_speed_half = 70U;
  ASSERT_TRUE(!sample(&w, idle, 5200000, 25));
  ASSERT_TRUE(!sample(&w, idle, 5700000, 25));
  ASSERT_TRUE(!w.blocked && !w.pending);
  ASSERT_TRUE(!sample(&w, idle, 5800000, 40));
  ASSERT_TRUE(!sample(&w, idle, 6279999, 40));
  ASSERT_TRUE(!sample(&w, other, 6300000, 40));
  ASSERT_TRUE(!w.pending && !w.blocked);
  ASSERT_TRUE(sample(&w, idle, 6300100, 40));
  ctx.last_di_state.digital_speed_half = 64;
  ASSERT_TRUE(sample(&w, idle, 6900000, 40));
  ASSERT_EQ(out.data[3], 5U);

  w = (FsdSpeedWheel){0};
  ASSERT_TRUE(!sample(&w, idle, 0, 35));
  ASSERT_TRUE(!sample(&w, other, 1500001, 35));
  FsdCanPacket manual = idle;
  manual.data[3]++;
  ASSERT_TRUE(!sample(&w, manual, 1600000, 0));
  ASSERT_TRUE(!sample(&w, idle, 2300000, 35));
  ASSERT_TRUE(w.blocked);

  w = (FsdSpeedWheel){0};
  ASSERT_TRUE(!sample(&w, idle, 0, 35));
  other.ts_us = 500000;
  ASSERT_TRUE(!fsd_speed_wheel(&w, &ctx, &other, 35, false, &out));
  ctx.last_di_state.digital_speed_half = 60;
  const FsdHybridContext good = ctx;
  // A lower target must not undo a higher setting, even after a pending step.
  w = (FsdSpeedWheel){0};
  ASSERT_TRUE(!sample(&w, idle, 0U, 35));
  ASSERT_TRUE(sample(&w, idle, 500000U, 35));
  ctx.last_di_state.digital_speed_half = 70;
  ASSERT_TRUE(!sample(&w, idle, 600000U, 34));
  ASSERT_TRUE(!sample(&w, idle, 1100000U, 34));
  ASSERT_TRUE(!w.blocked && !w.pending);

  w = (FsdSpeedWheel){0};
  // Bench feedback after a five-tick request from 66 was 70, not 71.
  ctx.last_di_state.digital_speed_half = 132U;
  ASSERT_TRUE(!sample(&w, idle, 0U, 80));
  for (unsigned i = 1; i <= 3; ++i) {
    ASSERT_TRUE(sample(&w, idle, i * 500000U, 80));
    ASSERT_EQ(out.data[3], 5U);
    ctx.last_di_state.digital_speed_half = (uint16_t)(130U + 10U * i);
  }
  ASSERT_TRUE(!sample(&w, idle, 2000000U, 80));
  ASSERT_TRUE(!w.blocked && !w.pending);

  w = (FsdSpeedWheel){0};
  ctx.last_di_state.digital_speed_half = 132U;
  ASSERT_TRUE(!sample(&w, idle, 0U, 80));
  ASSERT_TRUE(sample(&w, idle, 500000U, 80));
  ctx.last_di_state.digital_speed_half = 138U;
  ASSERT_TRUE(!sample(&w, idle, 600000U, 80));
  ASSERT_TRUE(!w.blocked && !w.pending);
  ctx.state = HYBRID_STATE_COOP_ACTIVE;
  ASSERT_TRUE(sample(&w, idle, 1000000U, 80));
  ctx.last_di_state.digital_speed_half = 156U;
  ctx.state = HYBRID_STATE_COOP_RETURNING;
  ASSERT_TRUE(sample(&w, idle, 1500000U, 80));
  ASSERT_EQ(out.data[3], 1U);
  ctx.state = HYBRID_STATE_PASSTHROUGH;

  w = (FsdSpeedWheel){0};
  int current = 66;
  ctx.last_di_state.digital_speed_half = (uint16_t)(current * 2);
  ASSERT_TRUE(!sample(&w, idle, 0U, 80));
  for (unsigned i = 1; i <= 6; ++i) {
    ASSERT_TRUE(sample(&w, idle, i * 500000U, 80));
    const int amount = (i <= 2U) ? 5 : 1;
    ASSERT_EQ(out.data[1], 0x55U);
    ASSERT_EQ(out.data[3], amount);
    current += amount;
    ctx.last_di_state.digital_speed_half = (uint16_t)(current * 2);
  }
  ASSERT_EQ(current, 80);
  ASSERT_TRUE(!sample(&w, idle, 3500000U, 80));
  ASSERT_TRUE(!w.blocked && !w.pending);
  for (unsigned i = 0; i < 13; ++i) {
    ctx = good;
    w = (FsdSpeedWheel){0};
    ASSERT_TRUE(!sample(&w, idle, 0, 35));
    switch (i) {
      case 0: ctx.aeb_active = true; break;
      case 1: ctx.last_di_state.speed_units_kph = false; break;
      case 2: ctx.last_esp_status.brake_pressed = true; break;
      case 3: ctx.last_di_sys.accel_pedal_pos_raw = 2U; break;
      case 4: ctx.last_di_state.cruise_state = 7U; break;
      case 5: ctx.last_das_status.autopilot_state = FSD_AP_AVAILABLE; break;
      case 6: ctx.last_di_sys.gear = FSD_GEAR_P; break;
      case 7: ctx.fault_mask = FSD_FAULT_RX_TIMEOUT; break;
      case 8: ctx.safety.slots[FSD_RX_SLOT_DI_STATE].checksum_ok = false; break;
      case 9: ctx.last_das_status.fused_speed_limit_kph = 0; break;
      case 10: ctx.state = HYBRID_STATE_BOOT_BYPASS; break;
      case 11: ctx.state = HYBRID_STATE_ARMING_WAIT; break;
      case 12: ctx.state = HYBRID_STATE_FAULT_BYPASS; break;
    }
    ASSERT_TRUE(!sample(&w, idle, 500000, 35));
  }
  for (unsigned ap = 0; ap < 16; ++ap) {
    if (ap == FSD_AP_ACTIVE_FSD) { continue; }
    ctx = good;
    w = (FsdSpeedWheel){0};
    ASSERT_TRUE(!sample(&w, idle, 0, 35));
    ctx.last_das_status.autopilot_state = (uint8_t)ap;
    ASSERT_TRUE(!sample(&w, idle, 500000, 35));
    ctx.last_das_status.autopilot_state = FSD_AP_ACTIVE_FSD;
    ASSERT_TRUE(!sample(&w, idle, 510000, 35));
    ASSERT_TRUE(sample(&w, idle, 1010000, 35));
  }

  // A setpoint change without a wheel input is re-evaluated against the target.
  ctx = good;
  ctx.last_das_status.fused_speed_limit_kph = 40;
  ctx.last_di_state.digital_speed_half = 120;
  w = (FsdSpeedWheel){0};
  ASSERT_TRUE(!sample(&w, idle, 0, 60));
  ASSERT_TRUE(!sample(&w, idle, 500000, 60));
  ctx.last_di_state.digital_speed_half = 130;
  ASSERT_TRUE(!sample(&w, idle, 600000, 60));
  ASSERT_TRUE(!w.blocked);
  ctx.last_di_state.digital_speed_half = 110;
  ASSERT_TRUE(sample(&w, idle, 700000, 60));
  ASSERT_EQ(out.data[3], 5U);
  ctx.last_di_state.digital_speed_half = 124;
  ASSERT_TRUE(!sample(&w, idle, 1900000, 60));
  ASSERT_TRUE(!w.blocked && !w.pending);
  ASSERT_TRUE(!sample(&w, idle, 2400000, 65));
  ASSERT_TRUE(sample(&w, idle, 2900000, 65));
  ASSERT_TRUE(!sample(&w, manual, 4100000, 65));
  ASSERT_TRUE(w.blocked);
  ASSERT_TRUE(!sample(&w, idle, 4600000, 65));
  const uint8_t input[] = {0x56U, 0x59U, 0x65U};
  for (unsigned i = 0; i < sizeof(input); i++) {
    ctx = good;
    w = (FsdSpeedWheel){0};
    FsdCanPacket pressed = idle;
    pressed.data[1] = input[i];
    ASSERT_TRUE(!sample(&w, idle, 0, 35));
    ASSERT_TRUE(!sample(&w, pressed, 500000, 35));
    ASSERT_TRUE(w.blocked);
    ASSERT_TRUE(!sample(&w, idle, 1100000, 35));
  }
  ctx = good;
  w = (FsdSpeedWheel){0};
  ASSERT_TRUE(!sample(&w, idle, 0, 35));
  FsdCanPacket non_idle = idle;
  non_idle.data[2] = 1U;
  ASSERT_TRUE(!sample(&w, non_idle, 500000, 35));
  ASSERT_TRUE(!sample(&w, other, 510000, 35));
  puts("test_speed_wheel: OK");
}
