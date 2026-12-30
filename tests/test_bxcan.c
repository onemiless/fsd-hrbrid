#include <assert.h>
#include <stdio.h>
#include "firmware/app/can_wire.h"
#include "firmware/bsp/health.h"

// Use the device register layout and bit masks without Cortex-M intrinsics.
#define __CORE_CM4_H_GENERIC
#define __CORE_CM4_H_DEPENDANT
#define __IO volatile
#include "firmware/bsp/stm32f4/inc/stm32f413xx.h"
#undef CAN1
#undef CAN2
#undef CAN3
#define PANDA_CAN_CNT 3U
static CAN_TypeDef regs[PANDA_CAN_CNT];
#define CAN1 (&regs[0])
#define CAN2 (&regs[1])
#define CAN3 (&regs[2])
static can_health_t can_health[PANDA_CAN_CNT];
static struct { unsigned call_rate; } interrupts[128];
static unsigned done, failed, vehicle_errors;
static void fsd_bsp_vehicle_error(void) { ++vehicle_errors; }
#define CANIF_FROM_CAN_NUM(n) cans[n]
#define BUS_NUM_FROM_CAN_NUM(n) (n)
#define REGISTER_INTERRUPT(irq, handler, rate, fault) (void)handler;
#define ENTER_CRITICAL()
#define EXIT_CRITICAL()
#define llcan_set_speed(c, speed, loop, mask) ((void)(c), (void)bus_number, true)
#define llcan_init(c) ((void)(c), true)
#define can_pop(q, p) ((void)(p), false)
#define can_check_checksum(p) true
#define refresh_can_tx_slots_available()
#define BYTE_ARRAY_TO_WORD(dst, src)
#define WORD_TO_BYTE_ARRAY(dst, src)
#define MIN(a,b) ((a) < (b) ? (a) : (b))
#define can_set_checksum(p) ((void)(p))
#define fsd_bsp_can_rx_hook(p)
#define led_set(led, value)
#define fsd_bsp_can_tx_done_hook(bus, addr, ext, drained) ((void)(bus), (void)(addr), ++done)
static void fsd_bsp_can_tx_failed_hook(void) { ++failed; }

#define EMPTY (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)
static uint32_t abort_result;
static void delay(unsigned ticks) {
  (void)ticks;
  assert(CAN1->TSR & CAN_TSR_ABRQ0);
  CAN1->TSR = EMPTY | CAN_TSR_RQCP0 | abort_result;
}
#include "firmware/bsp/drivers/bxcan.h"

#define STM32F4
#define FSD_BLACK_PANDA 1
#define CAN_SILENT_BUS1_MASK 2U
#define can_clear(q) ((void)0)
#define register_set_bits(addr, val) (*(addr) |= (val))
#define register_clear_bits(addr, val) (*(addr) &= ~(val))
static bool vehicle_initialized;
static uint8_t can_silent_mask = CAN_SILENT_BUS1_MASK;
#include "firmware/app/vehicle_hal.h"

int main(void) {
  CAN1->TSR = CAN2->TSR = CAN3->TSR = EMPTY;
  assert(!hal_vehicle_tx_busy());
  for (unsigned i = 0; i < 3; i += 2) {
    regs[i].RF0R = 1U;
    assert(hal_vehicle_tx_busy());
    regs[i].RF0R = 0U;
    regs[i].TSR = EMPTY & ~CAN_TSR_TME0;
    assert(hal_vehicle_tx_busy());
    regs[i].TSR = EMPTY | CAN_TSR_RQCP0;
    assert(hal_vehicle_tx_busy());
    regs[i].TSR = EMPTY;
    assert(!hal_vehicle_tx_busy());
  }
  CAN2->TSR = 0U;
  assert(hal_vehicle_tx_busy());
  CAN1->TSR = CAN3->TSR = 0U;
  assert(!hal_vehicle_bus(true));
  vehicle_initialized = true;
  CAN2->BTR = CAN_BTR_SILM | 0x123U;
  CAN2->MCR = CAN_MCR_NART;
  assert(hal_vehicle_bus(true));
  assert(!hal_vehicle_ready() && (CAN2->MCR & CAN_MCR_INRQ));
  CAN2->MSR = CAN_MSR_INAK;
  assert(!hal_vehicle_ready() && CAN2->BTR == 0x123U && CAN2->MCR == CAN_MCR_NART);
  assert(!hal_vehicle_ready());
  CAN2->MSR = 0U;
  assert(hal_vehicle_ready() && can_silent_mask == 0U);
  assert(CAN1->MCR == 0U && CAN3->MCR == 0U);
  CAN2->TSR = EMPTY;
  assert(hal_vehicle_bus(false) && can_silent_mask == CAN_SILENT_BUS1_MASK);
  CAN1->ESR = CAN_ESR_EWGF | (103U << CAN_ESR_REC_Pos) | (8U << CAN_ESR_TEC_Pos);
  CAN1_SCE_IRQ_Handler();
  assert(can_health[0].error_warning && can_health[0].receive_error_cnt == 103U);
  assert(CAN1->MSR == CAN_MSR_ERRI && CAN1->TSR == 0U && failed == 0U);
  CAN1->TSR = EMPTY | CAN_TSR_RQCP0 | CAN_TSR_TXOK0;
  process_can(0);
  assert(done == 1U && can_health[0].total_tx_cnt == 1U);

  const uint32_t errors[] = {CAN_ESR_EWGF | (96U << CAN_ESR_TEC_Pos), CAN_ESR_EPVF | (128U << CAN_ESR_TEC_Pos), CAN_ESR_BOFF};
  for (unsigned i = 0; i < 3; ++i) {
    CAN1->ESR = errors[i];
    CAN1->TSR = EMPTY;
    can_sce(0);
    assert(failed == i);
    CAN1->TSR = 0;
    can_sce(0);
    assert(failed == i + 1U);
  }

  failed = 0;
  assert(can_abort_hw_tx(0));
  process_can(0);
  assert(done == 1U);
  assert(failed == 0U && can_health[0].total_tx_lost_cnt == 0U);
  const uint32_t failures[] = {0U, CAN_TSR_TERR0, CAN_TSR_ALST0};
  for (unsigned i = 0; i < 3; ++i) {
    CAN1->TSR = EMPTY | CAN_TSR_RQCP0 | failures[i];
    process_can(0);
    assert(failed == i + 1U && can_health[0].total_tx_lost_cnt == failed);
  }
  // A real completion can race the abort request.
  CAN1->TSR = 0;
  abort_result = CAN_TSR_TXOK0;
  assert(can_abort_hw_tx(0));
  process_can(0);
  assert(done == 2U && failed == 3U);
  CAN1->TSR = 0;
  abort_result = CAN_TSR_TERR0;
  assert(can_abort_hw_tx(0));
  process_can(0);
  assert(done == 2U && failed == 4U);
  CAN2->ESR = CAN_ESR_BOFF | CAN_ESR_EWGF;
  CAN2->TSR = 0U;
  CAN2_SCE_IRQ_Handler();
  assert(vehicle_errors == 1 && CAN2->TSR == CAN_TSR_ABRQ0);
  CAN2->TSR = EMPTY | CAN_TSR_RQCP0 | CAN_TSR_TERR0;
  CAN2_TX_IRQ_Handler();
  assert(can_health[1].total_tx_lost_cnt == 1U && failed == 4U);
  CAN3->TSR = EMPTY | CAN_TSR_RQCP0 | CAN_TSR_TERR0;
  CAN3_TX_IRQ_Handler();
  assert(failed == 5U);
  puts("test_bxcan: OK");
  return 0;
}
