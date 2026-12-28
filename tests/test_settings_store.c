#include "tests/test_helpers.h"
#define FSD_BLACK_PANDA 1
#define FSD_ALLOW_M3_COOP 1
#define FSD_DEFAULT_COOP_ENABLED 1
#include "firmware/app/hybrid_bridge.h"

static bool relay_open(void) { return false; }

static uint32_t flash[2][FSD_SETTINGS_SLOTS * FSD_SETTINGS_WORDS];
static unsigned writes, erases, cut;
static bool fail_after_erase;

static bool program(const uint32_t *addr, uint32_t value) {
  ASSERT_EQ(*addr, UINT32_MAX);
  if (writes == cut) { return false; }
  *(uint32_t *)addr = value;
  ++writes;
  return true;
}

static bool erase(uint8_t sector) {
  ASSERT_TRUE(sector == 5U || sector == 6U);
  memset(flash[sector - 5U], 0xFF, sizeof(flash[0]));
  ++erases;
  return !fail_after_erase;
}

int main(void) {
  FsdSettingsStore s = {.sector = {flash[0], flash[1]}, .write = program, .erase = erase};
  uint8_t a[37] = {1, 2, 3}, b[37] = {1, 2, 1}, readback[37];
  b[36] = 42U;
  memset(flash, 0xFF, sizeof(flash));
  cut = UINT32_MAX;
  ASSERT_TRUE(fsd_settings_prepare(&s));
  ASSERT_TRUE(!fsd_settings_load(&s, readback));
  ASSERT_TRUE(fsd_settings_save(&s, a));
  const unsigned per_pair = writes;
  ASSERT_TRUE(fsd_settings_save(&s, a));
  ASSERT_EQ(writes, per_pair);

  // Power loss before any word of either copy. Restore from flash alone.
  for (unsigned n = 0U; n < per_pair; ++n) {
    for (unsigned side = 0; side < 2U; ++side) {
      memset(flash[side] + FSD_SETTINGS_WORDS, 0xFF, sizeof(flash[side]) - 64U);
    }
    ASSERT_TRUE(fsd_settings_prepare(&s));
    cut = writes + n;
    ASSERT_TRUE(!fsd_settings_save(&s, b));
    cut = UINT32_MAX;
    ASSERT_TRUE(fsd_settings_prepare(&s));
    ASSERT_TRUE(fsd_settings_load(&s, readback));
    ASSERT_EQ(memcmp(readback, n < per_pair / 2U ? a : b, sizeof(a)), 0);
    ASSERT_EQ(memcmp(s.latest[0], s.latest[1], 64U), 0);
  }

  flash[1][FSD_SETTINGS_WORDS + 2] ^= 1U;
  ASSERT_TRUE(fsd_settings_prepare(&s));
  ASSERT_TRUE(fsd_settings_load(&s, readback));
  ASSERT_EQ(memcmp(readback, b, sizeof(b)), 0);
  ASSERT_EQ(memcmp(s.latest[0], s.latest[1], 64U), 0);

  // Exhaustion must not cause an erase while the firmware is running.
  for (unsigned n = 0; n < FSD_SETTINGS_SLOTS; ++n) {
    a[8] = (uint8_t)n;
    if (!fsd_settings_save(&s, a)) { break; }
  }
  ASSERT_EQ(s.next[1], FSD_SETTINGS_SLOTS);
  ASSERT_EQ(erases, 0);
  ASSERT_TRUE(fsd_settings_load(&s, b));
  fail_after_erase = true;
  ASSERT_TRUE(!fsd_settings_prepare(&s));
  fail_after_erase = false;
  ASSERT_TRUE(fsd_settings_prepare(&s));
  ASSERT_TRUE(fsd_settings_load(&s, readback));
  ASSERT_EQ(memcmp(readback, b, sizeof(b)), 0);
  ASSERT_EQ(memcmp(s.latest[0], s.latest[1], 64U), 0);
  ASSERT_EQ(erases, 2);

  flash[0][FSD_SETTINGS_SLOTS * FSD_SETTINGS_WORDS - 1U] = 0U;
  ASSERT_TRUE(!fsd_settings_prepare(&s));
  ASSERT_TRUE(!fsd_settings_save(&s, b));
  ASSERT_EQ(erases, 2);
  memset(flash, 0xFF, sizeof(flash));
  FsdFw fw;
  const FsdFwHal hal = {.relay_driven = relay_open};
  fsd_fw_init(&fw, &hal, FSD_FW_HW_TYPE_BLACK);
  fsd_black_restore(&fw, &s);
  fw.can_ready = true;
  fsd_black_save(&fw, 0U);
  const unsigned before = writes;
  uint8_t resp[64];
  for (unsigned fingers = 3U; fingers <= 5U; ++fingers) {
    fw.relay_engaged = true;
    fsd_fw_touch(&fw, fingers, 100U);
    fsd_fw_touch(&fw, 0U, 1000U);
    fsd_black_save(&fw, 2000U);
    ASSERT_EQ(fsd_black_settings_status(&fw), 1U);
    ASSERT_EQ(fsd_fw_on_host_control(&fw, 0, 0xAD, 0x5253, 0, resp, 2000U), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_ERR_LOCKED_DRIVING);
    fw.relay_engaged = false;
    fsd_black_snapshot(&fw, a);
    fsd_black_save(&fw, 3000U);
    ASSERT_EQ(fsd_black_settings_status(&fw), 0U);
    fsd_fw_init(&fw, &hal, FSD_FW_HW_TYPE_BLACK);
    fsd_black_restore(&fw, &s);
    fw.can_ready = true;
    fsd_black_snapshot(&fw, b);
    ASSERT_EQ(memcmp(a, b, sizeof(b)), 0);
    ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
    ASSERT_EQ(fw.ctx.cfg.arm_while_ap_active, 0U);
  }
  ASSERT_EQ(writes, before + 3U * per_pair);
  ASSERT_EQ(fsd_fw_on_host_control(&fw, 0, 0xAD, 0x5253, 0, resp, 4000U), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  fsd_black_save(&fw, 5000U);
  ASSERT_EQ(fsd_fw_on_host_control(&fw, 0, 0xAC, 0, 0, resp, 6000U), 1U);
  ASSERT_EQ(resp[0], 0U);
  ASSERT_EQ(fw.assist_flags, 3U);
  ASSERT_EQ(fw.ctx.cfg.enabled, 1U);
  puts("test_settings_store: OK");
  return 0;
}
