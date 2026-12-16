#pragma once

#include <stdbool.h>

// Each controller init wait (~1 ms per count) is short so a per-tick re-init (one controller,
// at most 4 waits on FDCAN) stays far inside the ~500 ms IWDG window.
#define CAN_INIT_TIMEOUT_MS 20U
#define USBPACKET_MAX_SIZE 0x40U
#define MAX_CAN_MSGS_PER_USB_BULK_TRANSFER 51U
#define MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER 170U

// USB definitions
#define USB_VID 0x3801U

#ifdef BOOTSTUB
  #define USB_PID 0xDDEEU
#else
  #define USB_PID 0xDDCCU
#endif

// platform includes
#ifdef STM32H7
  #include "firmware/bsp/stm32h7/stm32h7_config.h"
#elif defined(STM32F4)
  #include "firmware/bsp/stm32f4/stm32f4_config.h"
#else
  // TODO: uncomment this, cppcheck complains
  // building for tests
  //#include "fake_stm.h"
#endif
