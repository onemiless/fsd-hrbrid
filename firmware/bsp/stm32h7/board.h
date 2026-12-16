#pragma once

// ///////////////////////////////////////////////////////////// //
// Hardware abstraction layer for all different supported boards //
// ///////////////////////////////////////////////////////////// //
#include "firmware/bsp/boards/board_declarations.h"
#include "firmware/bsp/boards/unused_funcs.h"

// ///// Board definition and detection ///// //
#include "firmware/bsp/stm32h7/lladc.h"
#include "firmware/bsp/stm32h7/lldts.h"
#include "firmware/bsp/drivers/harness.h"
#include "firmware/bsp/drivers/fan.h"
#include "firmware/bsp/stm32h7/llfan.h"
#include "firmware/bsp/drivers/fake_siren.h"
#include "firmware/bsp/drivers/clock_source.h"
#include "firmware/bsp/boards/red.h"
#include "firmware/bsp/boards/tres.h"


void detect_board_type(void) {
  // On STM32H7 pandas, we use two different sets of pins.
  const uint8_t id1 = detect_with_pull(GPIOF, 7, PULL_UP) |
                     (detect_with_pull(GPIOF, 8, PULL_UP) << 1U) |
                     (detect_with_pull(GPIOF, 9, PULL_UP) << 2U) |
                     (detect_with_pull(GPIOF, 10, PULL_UP) << 3U);

  const uint8_t id2 = detect_with_pull(GPIOD, 4, PULL_UP) |
                     (detect_with_pull(GPIOD, 5, PULL_UP) << 1U) |
                     (detect_with_pull(GPIOD, 6, PULL_UP) << 2U) |
                     (detect_with_pull(GPIOD, 7, PULL_UP) << 3U);

  // fsd-hybrid supports Tres (Comma 3X) only on H7; anything else is UNKNOWN and halts in main().
  if ((id2 != 3U) && (id1 == 2U)) {
    hw_type = HW_TYPE_TRES;
    current_board = &board_tres;
  } else {
    hw_type = HW_TYPE_UNKNOWN;
    print("Hardware type is UNKNOWN!\n");
  }
}
