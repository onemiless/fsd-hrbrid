#include "stm32f4xx.h"
#include "stm32f4xx_hal_gpio_ex.h"
#define MCU_IDCODE 0x463U

#define CORE_FREQ 96U // in MHz
#define APB1_FREQ (CORE_FREQ/2U)
#define APB1_TIMER_FREQ (APB1_FREQ*2U)  // APB1 is multiplied by 2 for the timer peripherals
#define APB2_FREQ (CORE_FREQ/2U)
#define APB2_TIMER_FREQ (APB2_FREQ*2U)  // APB2 is multiplied by 2 for the timer peripherals

#define BOOTLOADER_ADDRESS 0x1FFF0004U

// Around (1Mbps / 8 bits/byte / 12 bytes per message)
#define CAN_INTERRUPT_RATE 12000U

#define MAX_LED_FADE 8192U

#define NUM_INTERRUPTS 102U                // There are 102 external interrupt sources (see stm32f413.h)

#define TICK_TIMER_IRQ TIM1_BRK_TIM9_IRQn
#define TICK_TIMER TIM9
#define TICK_TIMER_FREQ APB2_TIMER_FREQ  // TIM9 is clocked from APB2 (MHz)

#define MICROSECOND_TIMER TIM2

#define INTERRUPT_TIMER_IRQ TIM6_DAC_IRQn
#define INTERRUPT_TIMER TIM6

#define IND_WDG IWDG

#define PROVISION_CHUNK_ADDRESS 0x1FFF79E0U
#define DEVICE_SERIAL_NUMBER_ADDRESS 0x1FFF79C0U

#include "firmware/bsp/can.h"
#include "firmware/bsp/comms_definitions.h"

// SPI is H7-only (absent on DOS).
uint16_t spi_error_count = 0U;

#ifndef BOOTSTUB
  #include "firmware/bsp/main_definitions.h"
#else
  #include "firmware/bsp/bootstub_declarations.h"
#endif

#include "firmware/bsp/libc.h"
#include "firmware/bsp/sys/critical.h"
#include "firmware/bsp/sys/faults.h"
#include "firmware/bsp/utils.h"

#include "firmware/bsp/drivers/registers.h"
#include "firmware/bsp/drivers/interrupts.h"
#include "firmware/bsp/drivers/gpio.h"
#include "firmware/bsp/stm32f4/peripherals.h"
#include "firmware/bsp/stm32f4/interrupt_handlers.h"
#include "firmware/bsp/drivers/timers.h"
#include "firmware/bsp/stm32f4/board.h"
#include "firmware/bsp/stm32f4/clock.h"

#if !defined(BOOTSTUB)
  #include "firmware/bsp/drivers/debug.h"
#endif

#ifdef BOOTSTUB
  #include "firmware/bsp/stm32f4/llflash.h"
#else
  #include "firmware/bsp/stm32f4/llbxcan.h"
#endif

#include "firmware/bsp/stm32f4/llusb.h"

// unused
void spi_init(void) {};
void can_tx_comms_resume_spi(void) {};

void early_gpio_float(void) {
  RCC->AHB1ENR = RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;

  GPIOB->MODER = 0; GPIOC->MODER = 0;
  GPIOA->ODR = 0; GPIOB->ODR = 0; GPIOC->ODR = 0;
  GPIOA->PUPDR = 0; GPIOB->PUPDR = 0; GPIOC->PUPDR = 0;
}
