#pragma once

#include <stdint.h>

/*
 * Real STM32 Independent Watchdog (LSI ~32 kHz, /32 prescaler, reload 500 -> ~500 ms).
 * Kicked only by the 10 Hz supervisor tick. Any MCU hang (ISR storm, deadlock, HardFault
 * loop) resets the MCU; reset releases the open-drain relay GPIOs, so the harness falls
 * back to physical OEM pass-through. Once started the IWDG cannot be stopped; a system
 * reset (NVIC_SystemReset / DFU / softloader entry) clears it.
 * LSI tolerance (F4: 17..47 kHz) gives an effective 340..940 ms window vs a 100 ms kick.
 */
#define FSD_IWDG_KEY_START 0xCCCCU
#define FSD_IWDG_KEY_UNLOCK 0x5555U
#define FSD_IWDG_KEY_RELOAD 0xAAAAU
#define FSD_IWDG_PR_DIV32 3U
#define FSD_IWDG_RELOAD 500U

#if defined(STM32H7) || defined(STM32F4)

#if defined(STM32H7)
#define FSD_IWDG IWDG1
#else
#define FSD_IWDG IWDG
#endif

static inline void fsd_iwdg_init(void) {
  FSD_IWDG->KR = FSD_IWDG_KEY_START;   /* starts LSI + counter */
  FSD_IWDG->KR = FSD_IWDG_KEY_UNLOCK;  /* unlock PR / RLR */
  FSD_IWDG->PR = FSD_IWDG_PR_DIV32;
  FSD_IWDG->RLR = FSD_IWDG_RELOAD;
  /* Wait for PR/RLR to sync into the LSI domain; if LSI is dead the default timeout resets us */
  while (FSD_IWDG->SR != 0U) {
  }
  FSD_IWDG->KR = FSD_IWDG_KEY_RELOAD;
}

static inline void fsd_iwdg_kick(void) {
  FSD_IWDG->KR = FSD_IWDG_KEY_RELOAD;
}

#else

/* Host unit-test stub */
static inline void fsd_iwdg_init(void) {
}

static inline void fsd_iwdg_kick(void) {
}

#endif
