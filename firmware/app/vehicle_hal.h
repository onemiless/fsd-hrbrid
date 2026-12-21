#pragma once

// Only the optional CAN2 peripheral (logical Bus 1) changes operating mode.
// Party forwarding continues between ticks, including on a failed transition.
static bool vehicle_leaving_init;

static bool hal_vehicle_bus(bool enable) {
  if (!vehicle_initialized) { return false; }
  if (!enable) {
    // The relay has already dropped. Restore the silent listening configuration.
    can_clear(can_queues[1]);
    const bool cleared = can_abort_hw_tx(1U);
    can_silent_mask |= CAN_SILENT_BUS1_MASK;
    return can_set_speed(1U) && cleared;
  }
  vehicle_leaving_init = false;
#ifdef STM32F4
  register_set_bits(&CAN2->MCR, CAN_MCR_INRQ);
#else
  FDCAN2->CCCR |= FDCAN_CCCR_INIT;
#endif
  return true;
}

static bool hal_vehicle_ready(void) {
#ifdef STM32F4
  if (!vehicle_leaving_init) {
    if (!(CAN2->MSR & CAN_MSR_INAK)) { return false; }
    register_clear_bits(&CAN2->BTR, CAN_BTR_SILM);
    register_clear_bits(&CAN2->MCR, CAN_MCR_INRQ);
    vehicle_leaving_init = true;
    return false;
  }
  if ((CAN2->MSR & CAN_MSR_INAK) || (CAN2->BTR & CAN_BTR_SILM) || (CAN2->ESR & CAN_ESR_BOFF)) {
    return false;
  }
#else
  if (!vehicle_leaving_init) {
    if (!(FDCAN2->CCCR & FDCAN_CCCR_INIT)) { return false; }
    FDCAN2->CCCR |= FDCAN_CCCR_CCE;
    FDCAN2->CCCR &= ~FDCAN_CCCR_MON;
    FDCAN2->CCCR &= ~FDCAN_CCCR_INIT;
    vehicle_leaving_init = true;
    return false;
  }
  if (FDCAN2->CCCR & (FDCAN_CCCR_INIT | FDCAN_CCCR_MON)) { return false; }
#endif
  can_silent_mask &= (uint8_t)~CAN_SILENT_BUS1_MASK;
  return true;
}
