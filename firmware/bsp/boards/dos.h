#pragma once

#include "f4_can.h"

// /////////////////////// //
// Dos (STM32F4) + Harness //
// /////////////////////// //

static void dos_set_bootkick(BootState state) {
  set_gpio_output(GPIOC, 4, state != BOOT_BOOTKICK);
}

static void dos_set_ir_power(uint8_t percentage){
  pwm_set(TIM4, 2, percentage);
}

static void dos_set_fan_enabled(bool enabled){
  set_gpio_output(GPIOA, 1, enabled);
}

static void dos_set_siren(bool enabled){
  set_gpio_output(GPIOC, 12, enabled);
}

static uint32_t dos_read_voltage_mV(void){
  // PC2 (ADC1_IN12) is the SOM GPIO on DOS. Zero marks supply voltage unavailable.
  return 0U;
}

static bool dos_read_som_gpio (void){
  return (get_gpio_input(GPIOC, 2) != 0);
}

static void dos_init(void) {
  common_init_gpio();

  // A8,A15: normal CAN3 mode
  set_gpio_alternate(GPIOA, 8, GPIO_AF11_CAN3);
  set_gpio_alternate(GPIOA, 15, GPIO_AF11_CAN3);

  // C8: FAN PWM aka TIM3_CH3
  set_gpio_alternate(GPIOC, 8, GPIO_AF2_TIM3);

  // C2: SOM GPIO used as input (fan control at boot)
  set_gpio_mode(GPIOC, 2, MODE_INPUT);
  set_gpio_pullup(GPIOC, 2, PULL_DOWN);

  // Initialize IR PWM and set to 0%
  set_gpio_alternate(GPIOB, 7, GPIO_AF2_TIM4);
  pwm_init(TIM4, 2);
  dos_set_ir_power(0U);

  // Bootkick
  dos_set_bootkick(true);

  // Init clock source (camera strobe) using PWM
  clock_source_init(false);
}

board board_dos = {
  .harness_config = &f4_harness_config,
  .has_spi = false,
  .has_fan = true,
  .avdd_mV = 3300U,
  .fan_enable_cooldown_time = 3U,
  .init = dos_init,
  .enable_can_transceiver = f4_enable_can_transceiver,
  .led_GPIO = {GPIOC, GPIOC, GPIOC},
  .led_pin = {9, 7, 6},
  .set_can_mode = f4_set_can_mode,
  .read_voltage_mV = dos_read_voltage_mV,
  .read_current_mA = unused_read_current,
  .set_fan_enabled = dos_set_fan_enabled,
  .set_ir_power = dos_set_ir_power,
  .set_siren = dos_set_siren,
  .set_bootkick = dos_set_bootkick,
  .read_som_gpio = dos_read_som_gpio,
  .set_amp_enabled = unused_set_amp_enabled
};
