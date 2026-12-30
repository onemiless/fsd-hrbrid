#pragma once

#define BLACK_STOP_COOKIE 0x53544F50U
#define BLACK_WAKE_COOKIE 0x57414B45U
#define BLACK_STOP_OPTIONS (FLASH_OPTCR_WDG_SW | FLASH_OPTCR_nRST_STOP)

// Called after can_routing_init() on a fresh boot, before CAN or IWDG starts.
static void fsd_black_enter_stop(void) {
  if ((FLASH->OPTCR & BLACK_STOP_OPTIONS) != BLACK_STOP_OPTIONS || harness.status == HARNESS_STATUS_NC ||
      harness.relay_driven || harness_check_ignition()) {
    return;
  }

  const bool flipped = harness.status == HARNESS_STATUS_FLIPPED;
  const uint32_t vehicle_rx = flipped ? 12U : 5U;
  const uint32_t wake = (1U << 8) | (1U << vehicle_rx);

  // The released relay joins the two Party wires. PB8 and PA8 share EXTI8,
  // so select the car side. Keep the active transceivers listening, TX recessive.
  set_gpio_output(GPIOB, 9U, true);
  set_gpio_output(GPIOA, 15U, true);
  set_gpio_output(GPIOB, vehicle_rx + 1U, true);
  SYSCFG->EXTICR[2] = flipped ? SYSCFG_EXTICR3_EXTI8_PA : SYSCFG_EXTICR3_EXTI8_PB;
  if (flipped) {
    SYSCFG->EXTICR[3] = SYSCFG_EXTICR4_EXTI12_PB;
  } else {
    SYSCFG->EXTICR[1] = SYSCFG_EXTICR2_EXTI5_PB;
  }
  EXTI->PR = wake;
  EXTI->FTSR = wake;
  EXTI->IMR = wake;
  NVIC_EnableIRQ(EXTI9_5_IRQn);
  if (flipped) { NVIC_EnableIRQ(EXTI15_10_IRQn); }

  NVIC_DisableIRQ(INTERRUPT_TIMER_IRQ);
  INTERRUPT_TIMER->CR1 = 0U;
  ADC1->CR2 &= ~ADC_CR2_ADON;
  ADC->CCR &= ~(ADC_CCR_TSVREFE | ADC_CCR_VBATE);
  led_set(LED_RED, false);
  led_set(LED_GREEN, false);
  led_set(LED_BLUE, false);
  PWR->CR = (PWR->CR & ~PWR_CR_PDDS) | PWR_CR_LPDS | PWR_CR_FPDS | PWR_CR_CWUF;
  SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

  // PRIMASK stays set. A falling edge after this check makes WFI return
  // without dispatching an ISR on the temporary post-Stop HSI clock.
  if (get_gpio_input(GPIOA, 8U) && get_gpio_input(GPIOB, 8U) &&
      get_gpio_input(GPIOB, vehicle_rx) && !(EXTI->PR & wake)) {
    __DSB();
    __WFI();
    __ISB();
  }
  fault_cookie = BLACK_WAKE_COOKIE;
  NVIC_SystemReset();
}
