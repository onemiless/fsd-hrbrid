#include "tests/test_helpers.h"
#include "firmware/app/speed_wheel.h"

static FsdHybridContext ctx;
static FsdCanPacket idle = {.bus=1U, .addr=0x3C2U, .len=8U, .data={0xA1U,2,3,0x80U,5,6,7,8}};
static FsdCanPacket other = {.bus=1U, .addr=0x123U, .len=8U};
static FsdCanPacket out;

static bool sample(FsdSpeedWheel *w, FsdCanPacket rx, uint32_t now, uint8_t target) {
  rx.ts_us = ctx.gear_last_ts_us = now;
  for (unsigned i = 0; i < FSD_RX_SLOT_COUNT; ++i) {
    ctx.safety.slots[i].last_ts_us = now;
  }
  return fsd_speed_wheel(w, &ctx, &rx, target, &out);
}

int main(void) {
  fsd_safety_init(&ctx.safety);
  for (unsigned i = 0; i < FSD_RX_SLOT_COUNT; ++i) {
    ctx.safety.slots[i].seen = true;
    ctx.safety.slots[i].valid_samples = ctx.safety.slots[i].min_samples;
  }
  ctx.state = HYBRID_STATE_PASSTHROUGH;
  ctx.harness_ready = ctx.ignition_drive = ctx.intercept_settled = ctx.gear_fresh = true;
  ctx.last_di_sys.gear = FSD_GEAR_D;
  ctx.last_di_sys.accel_pedal_valid = true;
  ctx.last_das_status.autopilot_state = FSD_AP_AVAILABLE;
  ctx.last_das_status.fused_speed_limit_kph = 30;
  FsdCanPacket di = {.addr=FSD_CAN_ID_DI_STATE, .len=8U, .data={0,0x20,30,1}};
  ASSERT_TRUE(fsd_decode_di_state(&di, &ctx.last_di_state));
  ASSERT_EQ(ctx.last_di_state.digital_speed_half, 60);
  FsdSpeedWheel w = {0};
  ASSERT_TRUE(!sample(&w, other, 0, 35));
  ASSERT_TRUE(!sample(&w, idle, 100, 35));
  ASSERT_TRUE(!sample(&w, other, 500099, 35));
  ASSERT_TRUE(sample(&w, other, 500100, 35));
  ASSERT_EQ(out.addr, 0x3C2U);
  ASSERT_EQ(out.bus, 1U);
  ASSERT_EQ(out.data[3], 0x81U);
  out.data[3] = idle.data[3];
  ASSERT_EQ(memcmp(idle.data, out.data, 8), 0);
  ASSERT_TRUE(!sample(&w, other, 1000100, 35));
  ctx.last_di_state.digital_speed_half = 62;
  ASSERT_TRUE(sample(&w, idle, 1000200, 35));
  ASSERT_TRUE(!sample(&w, idle, 2200200, 35));
  ASSERT_TRUE(w.blocked);
  ASSERT_TRUE(!sample(&w, idle, 5000000, 35));
  ctx.last_di_state.cruise_state = 0;
  ASSERT_TRUE(!sample(&w, idle, 5050000, 0));
  ASSERT_TRUE(w.blocked);
  ctx.last_di_state.cruise_state = 1;
  ASSERT_TRUE(!sample(&w, idle, 5100000, 0));
  ASSERT_TRUE(!w.blocked);
  ctx.last_di_state.cruise_state = 2;
  ASSERT_TRUE(!sample(&w, idle, 5200000, 25));
  ASSERT_TRUE(sample(&w, other, 5700000, 25));
  ASSERT_EQ(out.data[3], 0xBFU);
  ctx.last_di_state.digital_speed_half = 64;
  ASSERT_TRUE(!sample(&w, idle, 6300000, 25));
  ASSERT_TRUE(w.blocked);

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
  ASSERT_TRUE(!fsd_speed_wheel(&w, &ctx, &other, 35, &out));
  const FsdHybridContext good = ctx;
  for (unsigned i = 0; i < 10; ++i) {
    ctx = good;
    w = (FsdSpeedWheel){0};
    ASSERT_TRUE(!sample(&w, idle, 0, 35));
    switch (i) {
      case 0: ctx.aeb_active = true; break;
      case 1: ctx.last_di_state.speed_units_kph = false; break;
      case 2: ctx.last_esp_status.brake_pressed = true; break;
      case 3: ctx.last_di_sys.accel_pedal_pos_raw = 2U; break;
      case 4: ctx.last_di_state.cruise_state = 7U; break;
      case 5: ctx.last_das_status.autopilot_state = FSD_AP_ACTIVE_FSD; break;
      case 6: ctx.last_di_sys.gear = FSD_GEAR_P; break;
      case 7: ctx.fault_mask = FSD_FAULT_RX_TIMEOUT; break;
      case 8: ctx.safety.slots[FSD_RX_SLOT_DI_STATE].checksum_ok = false; break;
      case 9: ctx.last_das_status.fused_speed_limit_kph = 0; break;
    }
    ASSERT_TRUE(!sample(&w, other, 500000, 35));
  }
  puts("test_speed_wheel: OK");
}
