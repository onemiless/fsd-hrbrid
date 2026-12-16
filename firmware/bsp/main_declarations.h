#pragma once

#include "firmware/bsp/drivers/drivers.h"

// ******************** Prototypes ********************
typedef struct board board;
typedef struct harness_configuration harness_configuration;
void pwm_init(TIM_TypeDef *TIM, uint8_t channel);
void pwm_set(TIM_TypeDef *TIM, uint8_t channel, uint8_t percentage);

// ********************* Globals **********************
// fsd-hybrid: no host heartbeat, siren or sound state. The C3 845 has zero
// influence on CAN forwarding, relay, or power state.
extern uint8_t hw_type;
extern board *current_board;
extern uint32_t uptime_cnt;
