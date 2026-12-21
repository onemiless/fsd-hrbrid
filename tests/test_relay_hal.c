#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define STM32F4
#define HARNESS_STATUS_NC 0U
#define CAN_SILENT_BUS1_MASK 2U
#define CAN_SILENT_ALL_MASK 7U
#define CAN_NUM_FROM_BUS_NUM(n) (2U - (n))

static struct { unsigned status; } harness;
static struct { bool can_ready; unsigned can_init_diag; } g_fw;
static bool g_party_active;
static unsigned can_silent_mask, fail_at;
static const unsigned can_queues[] = {0, 1, 2};
static char trace[32];
static unsigned pos;

static void set_intercept_relay(bool on, bool ignition) {
  assert(!ignition);
  trace[pos++] = on ? '+' : '-';
}
static void can_clear(unsigned bus) { trace[pos++] = (char)('a' + bus); }
static bool can_init(unsigned controller) {
  assert(can_silent_mask == CAN_SILENT_BUS1_MASK);
  trace[pos++] = (char)('0' + controller);
  return controller != fail_at;
}
static bool can_set_speed(unsigned controller) {
  assert(can_silent_mask == CAN_SILENT_ALL_MASK);
  trace[pos++] = (char)('A' + controller);
  return true;
}
static void request_can_reinit(void) { trace[pos++] = 'R'; }

#include "firmware/app/relay_hal.h"

int main(void) {
  harness.status = 2U;
  for (fail_at = 0; fail_at <= 2; fail_at += 2) {
    pos = 0;
    g_fw.can_ready = true;
    g_fw.can_init_diag = 0;
    hal_set_relay(true);
    assert(!g_party_active && !g_fw.can_ready && g_fw.can_init_diag == 0x10U);
    assert(strcmp(trace, fail_at == 0 ? "+ac0-CAR" : "+ac02-CAR") == 0);
  }
  pos = 0;
  g_fw.can_ready = true;
  hal_set_relay(true);
  assert(g_party_active && g_fw.can_ready);
  hal_set_relay(true);
  hal_set_relay(false);
  assert(!g_party_active && strcmp(trace, "+ac02+-CA") == 0);
  puts("test_relay_hal: OK");
  return 0;
}
