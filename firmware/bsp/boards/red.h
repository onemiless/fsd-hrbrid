#pragma once

#include "board_declarations.h"

// Minimal subset of the Red panda board file: Tres shares its 12V sense divider (ADC1 ch 2, 1:11).
static uint32_t red_read_voltage_mV(void){
  return adc_get_mV(&(const adc_signal_t) ADC_CHANNEL_DEFAULT(ADC1, 2)) * 11U;
}
