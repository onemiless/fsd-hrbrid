// fsd-hybrid M2a: standalone Panda STM32 firmware for Comma 3 (Dos, STM32F413, bxCAN)
// and Comma 3X (Tres, STM32H725, FDCAN). Links core/ directly; zero host-side safety logic.
//
// Execution model: main() explicitly sets every IRQ (CAN TX/RX/SCE, the 10 Hz TICK_TIMER, the
// 1 Hz INTERRUPT_TIMER, USB OTG, SPI CS EXTI, fan tach) to the single priority FSD_IRQ_PRIORITY,
// so no handler ever preempts another. All FsdFw state is touched only from those handlers and
// needs no locks; the main loop idles or fades the red LED. Every handler is bounded (SPI: see
// spi.h budget; CAN re-init: one controller per tick, CAN_INIT_TIMEOUT_MS waits) so the tick
// always kicks the ~500 ms IWDG in time.

// ********************* Includes *********************
#include "firmware/bsp/config.h"

#include "firmware/bsp/drivers/led.h"
#include "firmware/bsp/drivers/pwm.h"
#include "firmware/bsp/drivers/usb.h"
#include "firmware/bsp/drivers/simple_watchdog.h"
#include "firmware/bsp/drivers/bootkick.h"

#include "firmware/bsp/early_init.h"

#include "firmware/bsp/drivers/can_common.h"

static void fsd_bsp_vehicle_error(void);
#ifdef STM32H7
  #include "firmware/bsp/drivers/fdcan.h"
#else
  static void fsd_bsp_can_tx_failed_hook(void);
  #include "firmware/bsp/drivers/bxcan.h"
#endif

#include "firmware/bsp/can_comms.h"

#include "firmware/app/hw_iwdg.h"
#include "firmware/app/hybrid_bridge.h"
#ifdef FSD_BLACK_SETTINGS
#include "firmware/app/black_flash.h"
#include "firmware/app/black_sleep.h"
#include "firmware/app/black_stop.h"
#endif

// ***************************** state *****************************

#define FSD_IRQ_PRIORITY 1U

// Host fan control falls back to the stock "SOM up -> 30 %" policy after this much silence
#define HOST_FAN_TIMEOUT_S 5U
#define FAN_FALLBACK_PCT 30U

static FsdFw g_fw;
static void fsd_bsp_vehicle_error(void) {
  if (g_fw.vehicle_active) {
    g_fw.vehicle_failed = true;
  }
}
#ifdef STM32F4
static void fsd_bsp_can_tx_failed_hook(void) {
  fsd_fw_forward_failed(&g_fw);
}
#endif
static uint8_t prev_harness_status = HARNESS_STATUS_NC;
static uint32_t host_fan_age_s = HOST_FAN_TIMEOUT_S;

// Interception is prohibited (harness_ready = false) until CAN1 + CAN3 initialized cleanly
static bool g_party_active = false;
// main publishes these to the tick ISR. Without volatile, -Os can discard both startup stores.
static volatile bool g_can_ready = false;
static volatile bool g_can_reinit_pending = false;  // incremental re-init: one controller per 10 Hz tick
static uint8_t g_can_reinit_next = 0U;
static uint8_t g_can_reinit_ok = 0U;

// ***************************** HAL for the bridge *****************************

static void request_can_reinit(void) {
  g_can_ready = false;
  g_can_reinit_pending = true;
  g_can_reinit_next = 0U;
}

#include "firmware/app/relay_hal.h"

static bool hal_relay_driven(void) {
  return harness.relay_driven;
}

static bool hal_cancel_vehicle(void) {
  can_clear(can_queues[FSD_BUS_VEHICLE]);
  // A configuration write can arrive while 0/2 are forwarding. Never wait
  // for the optional controller here. A pending abort inhibits further events.
#ifdef STM32F4
  if ((CAN2->TSR & CAN_TSR_TME0) == 0U) {
    CAN2->TSR = CAN_TSR_ABRQ0;
    return false;
  }
#else
  if (FDCAN2->TXBRP != 0U) {
    FDCAN2->CCCR |= FDCAN_CCCR_INIT;
    return false;
  }
#endif
  return true;
}

#include "firmware/app/vehicle_hal.h"

static bool hal_can_tx(const CANPacket_t *pkt, uint8_t bus) {
  return can_send_internal(pkt, bus);
}

static void hal_can_abort_tx(void) {
  if (!can_abort_party_tx()) {
    g_fw.can_init_diag |= 0x20U;
    /* A controller did not confirm TX clear within the bounded wait: force incremental re-init */
    request_can_reinit();
  }
}

static bool hal_can_mirror(const CANPacket_t *pkt) {
  return can_mirror_push(pkt);
}

static void hal_mirror_reset_asm(uint8_t transport) {
  comms_can_reset(transport);
}

static void hal_mirror_clear(void) {
  can_clear(&can_rx_q);
}

static void hal_set_fan_pwm(uint8_t pct) {
  host_fan_age_s = 0U;
  fan_set_power(pct);
}

static uint16_t hal_read_fan_rpm(void) {
  return fan_state.rpm;
}

// 0xC2 serves the can_health[] snapshot the CAN ISRs maintain. It never reads controller
// registers: FDCAN PSR reads clear LEC/DLEC and are reserved for the FDCAN error ISR.
static uint32_t hal_read_can_health(uint8_t bus, uint8_t *out, uint32_t max_len) {
  COMPILE_TIME_ASSERT(sizeof(can_health_t) <= USBPACKET_MAX_SIZE);
  const uint8_t can_number = CAN_NUM_FROM_BUS_NUM(bus);
  can_health[can_number].can_speed = (bus_config[bus].can_speed / 10U);
  can_health[can_number].can_data_speed = (bus_config[bus].can_data_speed / 10U);
  can_health[can_number].canfd_enabled = bus_config[bus].canfd_enabled;
  can_health[can_number].brs_enabled = bus_config[bus].brs_enabled;
  can_health[can_number].canfd_non_iso = bus_config[bus].canfd_non_iso;
  const uint32_t n = MIN((uint32_t)sizeof(can_health_t), max_len);
  (void)memcpy(out, (uint8_t *)&can_health[can_number], n);
  return n;
}

static void hal_read_uid(uint8_t *out) {
  (void)memcpy(out, ((uint8_t *)UID_BASE), FSD_FW_UID_LEN);
}

static void hal_bootkick(bool ignition, bool recent_host_ping) {
  bootkick_tick(ignition, recent_host_ping);
}

// Called by fsd_fw_tick_10hz() only: the 0xD1 / 0xD8 reply went out a tick earlier and the
// maintenance gate was re-checked right before this call.
static void hal_enter_dfu(uint8_t mode) {
  enter_bootloader_mode = (mode == FSD_FW_DFU_SOFTLOADER) ? ENTER_SOFTLOADER_MAGIC : ENTER_BOOTLOADER_MAGIC;
  NVIC_SystemReset();
}

static void hal_mcu_reset(void) {
  NVIC_SystemReset();
}

static const FsdFwHal fw_hal = {
  .set_relay = hal_set_relay,
  .relay_driven = hal_relay_driven,
  .can_tx = hal_can_tx,
  .vehicle_bus = hal_vehicle_bus,
  .vehicle_ready = hal_vehicle_ready,
  .vehicle_tx_busy = hal_vehicle_tx_busy,
  .cancel_vehicle = hal_cancel_vehicle,
  .can_abort_tx = hal_can_abort_tx,
  .can_mirror = hal_can_mirror,
  .mirror_reset_asm = hal_mirror_reset_asm,
  .mirror_clear = hal_mirror_clear,
  .set_fan_pwm = hal_set_fan_pwm,
  .read_fan_rpm = hal_read_fan_rpm,
  .read_can_health = hal_read_can_health,
  .read_uid = hal_read_uid,
  .bootkick = hal_bootkick,
  .enter_dfu = hal_enter_dfu,
  .mcu_reset = hal_mcu_reset,
};

// ***************************** comms (USB EP0-3 / SPI) *****************************

void fsd_bsp_can_rx_hook(const CANPacket_t *pkt) {
  fsd_fw_on_can_rx(&g_fw, pkt, microsecond_timer_get());
}

void fsd_bsp_can_tx_done_hook(uint8_t bus_number, uint32_t addr, bool extended, bool bus_drained) {
  fsd_fw_on_can_tx_done(&g_fw, bus_number, addr, extended, bus_drained);
}

int comms_control_handler(ControlPacket_t *req, uint8_t *resp, uint8_t transport) {
  COMPILE_TIME_ASSERT((COMMS_TRANSPORT_USB == FSD_FW_TRANSPORT_USB) && (COMMS_TRANSPORT_SPI == FSD_FW_TRANSPORT_SPI));
  return (int)fsd_fw_on_host_control(&g_fw, transport, req->request, req->param1, req->param2, resp,
                                     microsecond_timer_get());
}

void comms_endpoint2_write(const uint8_t *data, uint32_t len) {
  // No debug UART / serial passthrough in fsd-hybrid
  UNUSED(data);
  UNUSED(len);
}

void comms_can_write(const uint8_t *data, uint32_t len) {
  // The 845 has zero CAN actuation authority: counted rejection, no TX queue is touched
  (void)fsd_fw_on_host_can_write(&g_fw, data, len, microsecond_timer_get());
  refresh_can_tx_slots_available();
}

// ***************************** main code *****************************

// cppcheck-suppress unusedFunction ; called from startup code
void __initialize_hardware_early(void) {
  early_initialization();
}

static void __attribute__ ((noinline)) enable_fpu(void) {
  // enable the FPU
  SCB->CPACR |= ((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
}

static void can_routing_init(void) {
  can_set_orientation(harness.status == HARNESS_STATUS_FLIPPED);
  current_board->set_can_mode(CAN_MODE_NORMAL);
}

// One bounded step of the CAN re-init: a single controller per call, so the IWDG-kicking tick
// is never blocked for more than a few CAN_INIT_TIMEOUT_MS waits. Retries until CAN1 + CAN3 pass.
static void can_reinit_step(void) {
  if (g_can_reinit_next == 0U) {
    can_routing_init();
    g_can_reinit_ok = 0U;
  }
  g_can_reinit_ok |= can_init_bus(g_can_reinit_next) ? (uint8_t)(1U << g_can_reinit_next) : 0U;
  g_can_reinit_next++;
  if (g_can_reinit_next >= PANDA_CAN_CNT) {
    g_can_reinit_next = 0U;
    // Publish only completed rounds. Keep the failure history through a later recovery.
    const uint8_t rounds = (uint8_t)((g_fw.can_init_diag >> 8U) + 1U);
    g_fw.can_init_diag = ((uint16_t)rounds << 8U) | (g_fw.can_init_diag & 0xF0U) | 8U | g_can_reinit_ok;
    g_can_ready = (g_can_reinit_ok & CAN_REQUIRED_MASK) == CAN_REQUIRED_MASK;
    g_can_reinit_pending = !g_can_ready;
  }
}

// called at exactly 10 Hz
static void tick_handler(void) {
  if (TICK_TIMER->SR != 0U) {
    static uint8_t loop_counter = 0U;

    fsd_iwdg_kick();

    // tick drivers at 10 Hz
    fan_tick();
    harness_tick();
#ifdef STM32F4
    // Refresh REC/TEC even after error interrupts stop.
    for (uint8_t i = 0U; i < PANDA_CAN_CNT; i++) {
      update_can_health_pkt(i, 0U);
    }
#endif
    simple_watchdog_kick();

    // Harness (re)plugged / flipped: physical bypass first, then re-init CAN routing one
    // controller per tick. Interception stays prohibited until CAN1 + CAN3 are back.
    // Inhibit arming on the first suspect sample. Reroute only after confirmation.
    static uint8_t candidate = 0xFFU;
    const bool stable = (harness.status == prev_harness_status) || (harness.status == candidate);
    candidate = harness.status;
    if (stable && (harness.status != prev_harness_status)) {
      g_fw.can_init_diag |= 0x40U;
      prev_harness_status = harness.status;
      fsd_fw_drop_relay(&g_fw);
      g_party_active = false;
      can_silent_mask = CAN_SILENT_ALL_MASK;
      request_can_reinit();
    }
    if (stable && g_can_reinit_pending) {
      can_reinit_step();
    }

    const uint32_t voltage_mV = current_board->read_voltage_mV();
    const bool ignition = harness_check_ignition();
    fsd_fw_tick_10hz(&g_fw, microsecond_timer_get(), harness.status, stable && g_can_ready, ignition,
                     (uint16_t)MIN(voltage_mV, 0xFFFFU));

#ifdef FSD_BLACK_SETTINGS
    fsd_black_save(&g_fw, microsecond_timer_get());
    static FsdBlackSleep sleep;
    const bool buses_ok = vehicle_initialized && !can_health[0].bus_off && !can_health[1].bus_off && !can_health[2].bus_off;
    if (!buses_ok) {
      sleep = (FsdBlackSleep){0};
    } else if (fsd_black_sleep_tick(&sleep, &g_fw, ignition) &&
               (FLASH->OPTCR & BLACK_STOP_OPTIONS) == BLACK_STOP_OPTIONS &&
               !((CAN1->RF0R | CAN2->RF0R | CAN3->RF0R) & CAN_RF0R_FMP0)) {
      // A software-started IWDG can only be stopped by reset. Do not change option bytes.
      RCC->CSR |= RCC_CSR_RMVF;
      fault_cookie = BLACK_STOP_COOKIE;
      NVIC_SystemReset();
    }
#endif

#ifdef FSD_BLACK_PANDA
    if (!black_leds_off) {
      if (g_fw.uptime_s >= 10U) {
        black_leds_off = true;
        led_set(LED_RED, false);
        led_set(LED_GREEN, false);
        led_set(LED_BLUE, false);
      } else {
        led_set(LED_RED, g_fw.tick_div < FSD_FW_TICKS_PER_S / 2U);
      }
    }
#endif

    // decimated to 1 Hz
    if (loop_counter == 0U) {
      led_set(LED_GREEN, g_fw.relay_engaged);
      led_set(LED_BLUE, false);  // turned back on by CAN RX

      if (host_fan_age_s < HOST_FAN_TIMEOUT_S) {
        host_fan_age_s += 1U;
      } else {
        fan_set_power(current_board->read_som_gpio() ? FAN_FALLBACK_PCT : 0U);
      }

      check_registers();
      uptime_cnt += 1U;
    }

    loop_counter++;
    loop_counter %= FSD_FW_TICKS_PER_S;
  }
  TICK_TIMER->SR = 0;
}

int main(void) {
  // Init interrupt table
  init_interrupts(true);

  // shouldn't have interrupts here, but just in case
  disable_interrupts();

  // init early devices
  clock_init();
  peripherals_init();
  detect_board_type();
#ifdef FSD_BLACK_SETTINGS
  const uint32_t reset = RCC->CSR;
  const bool software_reset = (reset & RCC_CSR_SFTRSTF) &&
      !(reset & (RCC_CSR_BORRSTF | RCC_CSR_PORRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF));
  const bool sleep_boot = software_reset && fault_cookie == BLACK_STOP_COOKIE;
  black_leds_off = sleep_boot || (software_reset && fault_cookie == BLACK_WAKE_COOKIE);
  fault_cookie = 0U;
#endif
  led_init();
  // red+green leds enabled until succesful USB/SPI init, as a debug indicator
  led_set(LED_RED, true);
  led_set(LED_GREEN, true);
  adc_init(ADC1);

  print("\n\n\n************************ FSD-HYBRID M2a ************************\n");

#ifdef FSD_BLACK_PANDA
  assert_fatal(hw_type == HW_TYPE_BLACK, "Expected Black Panda");
#else
  assert_fatal((hw_type == HW_TYPE_DOS) || (hw_type == HW_TYPE_TRES), "Unsupported board type");
#endif

  print("Config:\n");
  print("  Board type: 0x"); puth(hw_type); print("\n");
  print("  MCU UID: "); hexdump((const uint8_t *)UID_BASE, 12);

  // init board; relay released (OEM pass-through) until the FSM has armed
  current_board->init();
  harness_init();

  enable_fpu();
  microsecond_timer_init();

  current_board->set_siren(false);
  if (current_board->has_fan) {
    fan_init();
  }

  _Static_assert(_Generic(&g_can_ready, volatile bool *: 1, default: 0) &&
                 _Generic(&g_can_reinit_pending, volatile bool *: 1, default: 0),
                 "CAN startup state must be visible to the tick ISR");
  fsd_fw_init(&g_fw, &fw_hal, hw_type);
#ifdef FSD_BLACK_SETTINGS
  // Compaction can exceed the IWDG period. Only run it here, before CAN and the watchdog.
  fsd_black_restore(&g_fw, &black_store);
#endif

  // Bus 0 / 2 transceivers always on; bus 1 transceiver follows set_can_mode()
  current_board->enable_can_transceiver(1U, true);
  current_board->enable_can_transceiver(3U, true);
  can_silent_mask = CAN_SILENT_ALL_MASK;
  prev_harness_status = harness.status;
  can_routing_init();
#ifdef FSD_BLACK_SETTINGS
  if (sleep_boot) { fsd_black_enter_stop(); }
#endif
  g_can_ready = can_init_all();  // blocking is fine here: the IWDG is not running yet
  g_can_reinit_pending = !g_can_ready;
  if (!g_can_ready) { g_fw.can_init_diag |= 0x80U; }

  // software watchdog on the tick loop (fault bit only); the IWDG below does the reset
  simple_watchdog_init(FAULT_TICK_LOOP_WATCHDOG, (3U * 1000000U / FSD_FW_TICKS_PER_S));

  REGISTER_INTERRUPT(TICK_TIMER_IRQ, tick_handler, 12U, FAULT_INTERRUPT_RATE_TICK)
  tick_timer_init();

  // enable USB (right before interrupts or enum can fail!)
  usb_init();

  if (current_board->has_spi) {
    gpio_spi_init();
    spi_init();
  }

  led_set(LED_RED, false);
  led_set(LED_GREEN, false);
  led_set(LED_BLUE, false);

  fault_cookie = 0U;

  // Explicit single priority for every IRQ (CAN, TICK_TIMER, INTERRUPT_TIMER, USB, SPI, tach):
  // handlers serialize and never preempt each other; do not rely on reset defaults.
  for (uint32_t irq = 0U; irq < NUM_INTERRUPTS; irq++) {
    NVIC_SetPriority((IRQn_Type)irq, FSD_IRQ_PRIORITY);
  }

  // Hardware IWDG (~500 ms) after all blocking init; kicked only by the 10 Hz tick
  fsd_iwdg_init();

  print("**** INTERRUPTS ON ****\n");
  enable_interrupts();

#ifdef FSD_BLACK_PANDA
  while (true) { __WFI(); }
#else
  // LED should keep on blinking all the time
  while (true) {
    // useful for debugging, fade breaks = panda is overloaded
    for (uint32_t fade = 0U; fade < MAX_LED_FADE; fade += 1U) {
      led_set(LED_RED, true);
      delay(fade >> 4);
      led_set(LED_RED, false);
      delay((MAX_LED_FADE - fade) >> 4);
    }

    for (uint32_t fade = MAX_LED_FADE; fade > 0U; fade -= 1U) {
      led_set(LED_RED, true);
      delay(fade >> 4);
      led_set(LED_RED, false);
      delay((MAX_LED_FADE - fade) >> 4);
    }
  }

#endif
  return 0;
}
