#pragma once

static bool set_party_mode(uint8_t silent_mask) {
  can_silent_mask = silent_mask;
  const bool ok0 = can_set_speed(CAN_NUM_FROM_BUS_NUM(0U));
  const bool ok2 = can_set_speed(CAN_NUM_FROM_BUS_NUM(2U));
  return ok0 && ok2;
}

static void hal_set_relay(bool intercept) {
  if (intercept == g_party_active) {
    set_intercept_relay(intercept, false);
    return;
  }
  if (intercept && (harness.status != HARNESS_STATUS_NC)) {
#ifdef STM32F4
    // As in dev-sp, command the split before enabling CAN. Clear both logical
    // queues first: on a flipped harness physical CAN1 drains logical bus 2.
    set_intercept_relay(true, false);
    can_silent_mask = CAN_SILENT_BUS1_MASK;
    can_clear(can_queues[0]);
    can_clear(can_queues[2]);
    if (can_init(0U) && can_init(2U)) {
      g_party_active = true;
      return;
    }
#else
    if (set_party_mode(CAN_SILENT_BUS1_MASK)) {
      g_party_active = true;
      set_intercept_relay(true, false);
      return;
    }
#endif
  }

  set_intercept_relay(false, false);
  g_party_active = false;
  // A failed split may already have enabled one controller. Silence both before re-init.
  if (!set_party_mode(CAN_SILENT_ALL_MASK) || intercept) {
    g_fw.can_init_diag |= 0x10U;  // party mode switch failed
    g_fw.can_ready = false;
    request_can_reinit();
  }
}
