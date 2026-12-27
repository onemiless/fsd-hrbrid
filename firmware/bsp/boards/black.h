#pragma once

#include "f4_can.h"

// Standalone Black Panda, commaai/panda 998ac9d5 (see LICENSE.panda).
static void black_init(void) {
  common_init_gpio();
  set_gpio_alternate(GPIOA, 8, GPIO_AF11_CAN3);
  set_gpio_alternate(GPIOA, 15, GPIO_AF11_CAN3);

  // GPS off, USB load switch on (active low).
  set_gpio_output(GPIOC, 5, false);
  set_gpio_output(GPIOC, 12, false);
  set_gpio_output(GPIOB, 1, false);
}

static uint32_t black_read_voltage_mV(void) {
  static const adc_signal_t supply = ADC_CHANNEL_DEFAULT(ADC1, 12);
  return adc_get_mV(&supply) * 11U;
}

board board_black = {
  .harness_config = &f4_harness_config,
  .has_spi = false,
  .has_fan = false,
  .avdd_mV = 3300U,
  .init = black_init,
  .enable_can_transceiver = f4_enable_can_transceiver,
  .led_GPIO = {GPIOC, GPIOC, GPIOC},
  .led_pin = {9, 7, 6},
  .set_can_mode = f4_set_can_mode,
  .read_voltage_mV = black_read_voltage_mV,
  .read_current_mA = unused_read_current,
  .set_fan_enabled = unused_set_fan_enabled,
  .set_ir_power = unused_set_ir_power,
  .set_siren = unused_set_siren,
  .set_bootkick = unused_set_bootkick,
  .read_som_gpio = unused_read_som_gpio,
  .set_amp_enabled = unused_set_amp_enabled
};
