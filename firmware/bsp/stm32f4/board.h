// ///////////////////////////////////////////////////////////// //
// Hardware abstraction layer for all different supported boards //
// ///////////////////////////////////////////////////////////// //
#include "firmware/bsp/boards/board_declarations.h"
#include "firmware/bsp/boards/unused_funcs.h"

// ///// Board definition and detection ///// //
#include "firmware/bsp/stm32f4/lladc.h"
#include "firmware/bsp/drivers/harness.h"
#include "firmware/bsp/drivers/fan.h"
#include "firmware/bsp/stm32f4/llfan.h"
#include "firmware/bsp/drivers/clock_source.h"
#include "firmware/bsp/boards/dos.h"

void detect_board_type(void) {
  set_gpio_output(GPIOC, 14, 1);
  set_gpio_output(GPIOC, 5, 1);

  // This firmware targets the DOS (black panda) board. The GPIO straps on
  // some DOS units are not reliably detected, so default to DOS.
  hw_type = HW_TYPE_DOS;
  current_board = &board_dos;

  // Return A13 to the alt mode to fix SWD
  set_gpio_alternate(GPIOA, 13, GPIO_AF0_SWJ);
}
