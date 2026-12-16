/*
 * Freestanding ARM Cortex-M4F (C3 Dos STM32F4) & Cortex-M7 (C3X Tres STM32H7)
 * compilation smoke test verifying zero host-OS dependencies and zero warnings.
 */
#include "core/hybrid_fsm.h"

static FsdHybridContext g_ctx;

void fsd_mcu_init(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  fsd_hybrid_init(&g_ctx, &cfg);
}

int fsd_mcu_on_can_rx(FsdCanPacket *pkt) {
  return fsd_hybrid_process_rx_and_fwd(&g_ctx, pkt);
}

void fsd_mcu_tick_10hz(uint32_t now_us, bool harness_ready, uint16_t voltage_mv) {
  fsd_hybrid_tick_10hz(&g_ctx, now_us, harness_ready, voltage_mv);
}

bool fsd_mcu_want_relay(void) {
  return fsd_hybrid_want_relay_intercept(&g_ctx);
}

FsdHostGateResult fsd_mcu_host_cmd(FsdHostCmd cmd, uint32_t now_us) {
  return fsd_hybrid_check_host_cmd(&g_ctx, cmd, now_us);
}
