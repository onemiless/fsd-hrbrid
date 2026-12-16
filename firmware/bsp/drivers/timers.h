#pragma once

void microsecond_timer_init(void) {
  MICROSECOND_TIMER->PSC = (APB1_TIMER_FREQ - 1U);
  MICROSECOND_TIMER->CR1 = TIM_CR1_CEN;
  MICROSECOND_TIMER->EGR = TIM_EGR_UG;
}

uint32_t microsecond_timer_get(void) {
  return MICROSECOND_TIMER->CNT;
}

void interrupt_timer_init(void) {
  enable_interrupt_timer();
  REGISTER_INTERRUPT(INTERRUPT_TIMER_IRQ, interrupt_timer_handler, 2U, FAULT_INTERRUPT_RATE_INTERRUPTS)
  register_set(&(INTERRUPT_TIMER->PSC), ((uint16_t)(15.25*APB1_TIMER_FREQ)-1U), 0xFFFFU);
  register_set(&(INTERRUPT_TIMER->DIER), TIM_DIER_UIE, 0x5F5FU);
  register_set(&(INTERRUPT_TIMER->CR1), TIM_CR1_CEN, 0x3FU);
  INTERRUPT_TIMER->SR = 0;
  NVIC_EnableIRQ(INTERRUPT_TIMER_IRQ);
}

// Exact 10 Hz supervisor tick: prescale the timer clock to 10 kHz, then reload every 1000 counts (100 ms).
#define TICK_TIMER_HZ 10U
#define TICK_TIMER_CNT_HZ 10000U
void tick_timer_init(void) {
  register_set(&(TICK_TIMER->PSC), ((APB2_TIMER_FREQ * 1000000U) / TICK_TIMER_CNT_HZ) - 1U, 0xFFFFU);
  register_set(&(TICK_TIMER->ARR), (TICK_TIMER_CNT_HZ / TICK_TIMER_HZ) - 1U, 0xFFFFU);
  TICK_TIMER->EGR = TIM_EGR_UG;  // latch PSC/ARR now so the first period is already 100 ms
  TICK_TIMER->SR = 0;
  register_set(&(TICK_TIMER->DIER), TIM_DIER_UIE, 0x5F5FU);
  register_set(&(TICK_TIMER->CR1), TIM_CR1_CEN, 0x3FU);
  NVIC_EnableIRQ(TICK_TIMER_IRQ);
}
