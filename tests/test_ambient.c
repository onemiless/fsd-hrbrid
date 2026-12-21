#include "tests/test_helpers.h"
#include "firmware/app/ambient.h"

int main(void) {
  FsdAmbient a = {0};
  FsdLampStyle style = {100U, 30U, {255U, 0U, 0U}};
  FsdHybridContext ctx;
  FsdHybridConfig cfg = fsd_config_default_passthrough();
  fsd_hybrid_init(&ctx, &cfg);
  const uint32_t start = UINT32_MAX - 40000U;
  FsdCanPacket out;
  FsdCanPacket status = make_0x39b(1U, 0U, 0U, 1U, 0U, 80U, 0U, start);
  (void)fsd_hybrid_process_rx_and_fwd(&ctx, &status);
  FsdCanPacket lamp = {.bus = 1U, .addr = 0x679U, .len = 8U, .ts_us = start,
                       .data = {255U, 13U, 4U, 1U, 255U, 255U, 255U}};
  fsd_ambient_rx(&a, &lamp);
  ASSERT_TRUE(!fsd_ambient_tick(&a, &style, &ctx, start, &out));
  lamp.len = 7U;
  fsd_ambient_rx(&a, &lamp);
  ASSERT_TRUE(fsd_ambient_tick(&a, &style, &ctx, start, &out));
  const uint8_t left[] = {3U, 255U, 0U, 0U, 158U, 0xAEU, 0xFEU};
  ASSERT_EQ(out.addr, 0x679U);
  ASSERT_EQ(out.len, 7U);
  ASSERT_EQ(out.bus, 1U);
  ASSERT_EQ(memcmp(out.data, left, sizeof(left)), 0);
  ASSERT_TRUE(!fsd_ambient_tick(&a, &style, &ctx, start + 99999U, &out));

  FsdCanPacket lighting = {.addr = 0x3F5U, .bus = 1U, .len = 8U, .ts_us = start};
  lighting.data[3] = 0x10U;
  fsd_ambient_rx(&a, &lighting);
  FsdCanPacket display = {.addr = 0x3DFU, .bus = 1U, .len = 8U, .ts_us = start};
  fsd_ambient_rx(&a, &display);
  ctx.last_das_status.blindspot_right = 2U;
  ASSERT_TRUE(fsd_ambient_tick(&a, &style, &ctx, start + 100000U, &out));
  ASSERT_EQ(out.data[4], 228U);
  ASSERT_EQ(out.data[5], 0xFEU);
  ASSERT_EQ(out.data[6], 255U);
  ctx.last_das_status.blindspot_left = 3U;
  display.data[2] = 0x40U;
  fsd_ambient_rx(&a, &display);
  style = (FsdLampStyle){85U, 15U, {12U, 50U, 180U}};
  ASSERT_TRUE(fsd_ambient_tick(&a, &style, &ctx, start + 200000U, &out));
  ASSERT_EQ(out.data[4], 143U);
  ASSERT_EQ(memcmp(out.data + 1, style.rgb, 3U), 0);
  ASSERT_EQ(out.data[5], 0x56U);
  ASSERT_TRUE(!fsd_ambient_tick(&a, &style, &ctx, start + 1000001U, &out));
  lamp.ts_us = start + 1300000U;
  fsd_ambient_rx(&a, &lamp);
  ASSERT_TRUE(!fsd_ambient_tick(&a, &style, &ctx, lamp.ts_us, &out));

  memset(&a, 0, sizeof(a));
  FsdRxSlot *slot = &ctx.safety.slots[FSD_RX_SLOT_DAS_STATUS];
  for (unsigned i = 0; i <= 160; i++) {
    lamp.ts_us = start + i * 100000U;
    slot->last_ts_us = lamp.ts_us;
    fsd_ambient_rx(&a, &lamp);
    if (i == 100U) {
      ctx.last_das_status.blindspot_left = 1U;
    }
    ASSERT_EQ(fsd_ambient_tick(&a, &style, &ctx, lamp.ts_us, &out), (i < 150U) || (i >= 159U));
  }
  slot->last_ts_us = start + 25000000U;
  lamp.ts_us = slot->last_ts_us;
  fsd_ambient_rx(&a, &lamp);
  ASSERT_TRUE(!fsd_ambient_tick(&a, &style, &ctx, lamp.ts_us, &out));
  ctx.last_das_status.blindspot_left = 0U;
  ctx.last_das_status.blindspot_right = 0U;
  ASSERT_TRUE(!fsd_ambient_tick(&a, &style, &ctx, lamp.ts_us, &out));
  puts("test_ambient: OK");
  return 0;
}
