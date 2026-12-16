// fsd-hybrid M2a: standalone Panda STM32 firmware for Comma 3 (Dos, STM32F413, bxCAN)
// and Comma 3X (Tres, STM32H725, FDCAN). Links core/ directly; zero host-side safety logic.
//
// Execution model: every IRQ shares NVIC priority 0 (none is raised anywhere), so the CAN,
// USB, SPI and 10 Hz tick handlers never preempt each other. All FsdFw state is touched only
// from those handlers; the main loop only fades the red LED.

// ********************* Includes *********************
#include "firmware/bsp/config.h"

#include "firmware/bsp/drivers/led.h"
#include "firmware/bsp/drivers/pwm.h"
#include "firmware/bsp/drivers/usb.h"
#include "firmware/bsp/drivers/simple_watchdog.h"
#include "firmware/bsp/drivers/bootkick.h"

#include "firmware/bsp/early_init.h"

#include "firmware/bsp/drivers/can_common.h"

#ifdef STM32H7
  #include "firmware/bsp/drivers/fdcan.h"
#else
  #include "firmware/bsp/drivers/bxcan.h"
#endif

#include "firmware/bsp/can_comms.h"

#include "firmware/app/hw_iwdg.h"
#include "firmware/app/hybrid_bridge.h"

// ***************************** state *****************************

#define REBOOT_NONE 0U
#define REBOOT_ROM_DFU 1U
#define REBOOT_SOFTLOADER 2U
#define REBOOT_RESET 3U

// Host fan control falls back to the stock "SOM up -> 30 %" policy after this much silence
#define HOST_FAN_TIMEOUT_S 5U
#define FAN_FALLBACK_PCT 30U

static FsdFw g_fw;
static uint8_t pending_reboot = REBOOT_NONE;  // performed by the next tick, after the reply is sent
static uint8_t prev_harness_status = HARNESS_STATUS_NC;
static uint32_t host_fan_age_s = HOST_FAN_TIMEOUT_S;

// ***************************** HAL for the bridge *****************************

static void hal_set_relay(bool intercept) {
  set_intercept_relay(intercept, false);
}

static bool hal_relay_driven(void) {
  return harness.relay_driven;
}

static bool hal_can_tx(const CANPacket_t *pkt, uint8_t bus) {
  return can_send_internal(pkt, bus);
}

static bool hal_can_mirror(const CANPacket_t *pkt) {
  return can_mirror_push(pkt);
}

static void hal_mirror_reset_asm(void) {
  comms_can_reset();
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

static uint32_t hal_read_can_health(uint8_t bus, uint8_t *out, uint32_t max_len) {
  COMPILE_TIME_ASSERT(sizeof(can_health_t) <= USBPACKET_MAX_SIZE);
  const uint8_t can_number = CAN_NUM_FROM_BUS_NUM(bus);
  update_can_health_pkt(can_number, 0U);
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

static void hal_enter_dfu(uint8_t mode) {
  pending_reboot = (mode == FSD_FW_DFU_SOFTLOADER) ? REBOOT_SOFTLOADER : REBOOT_ROM_DFU;
}

static void hal_mcu_reset(void) {
  pending_reboot = REBOOT_RESET;
}

static const FsdFwHal fw_hal = {
  .set_relay = hal_set_relay,
  .relay_driven = hal_relay_driven,
  .can_tx = hal_can_tx,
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

int comms_control_handler(ControlPacket_t *req, uint8_t *resp) {
  return (int)fsd_fw_on_host_control(&g_fw, req->request, req->param1, req->param2, resp, microsecond_timer_get());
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

static void handle_pending_reboot(void) {
  if (pending_reboot == REBOOT_SOFTLOADER) {
    enter_bootloader_mode = ENTER_SOFTLOADER_MAGIC;
    NVIC_SystemReset();
  } else if (pending_reboot == REBOOT_ROM_DFU) {
    enter_bootloader_mode = ENTER_BOOTLOADER_MAGIC;
    NVIC_SystemReset();
  } else if (pending_reboot == REBOOT_RESET) {
    NVIC_SystemReset();
  } else {
    // nothing pending
  }
}

static void can_bus_init(void) {
  can_set_orientation(harness.status == HARNESS_STATUS_FLIPPED);
  current_board->set_can_mode(CAN_MODE_NORMAL);
  can_init_all();
}

// called at exactly 10 Hz
static void tick_handler(void) {
  if (TICK_TIMER->SR != 0U) {
    static uint8_t loop_counter = 0U;

    fsd_iwdg_kick();
    handle_pending_reboot();

    // tick drivers at 10 Hz
    fan_tick();
    harness_tick();  // orientation detection only runs while !harness.relay_driven
    simple_watchdog_kick();

    // re-init CAN routing when the harness is (re)plugged; only possible with the relay released
    if (harness.status != prev_harness_status) {
      prev_harness_status = harness.status;
      can_bus_init();
    }

    const uint32_t voltage_mV = current_board->read_voltage_mV();
    fsd_fw_tick_10hz(&g_fw, microsecond_timer_get(), harness.status, harness_check_ignition(),
                     (uint16_t)MIN(voltage_mV, 0xFFFFU));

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
  led_init();
  // red+green leds enabled until succesful USB/SPI init, as a debug indicator
  led_set(LED_RED, true);
  led_set(LED_GREEN, true);
  adc_init(ADC1);

  print("\n\n\n************************ FSD-HYBRID M2a ************************\n");

  // Dos (Comma 3) and Tres (Comma 3X) only
  assert_fatal((hw_type == HW_TYPE_DOS) || (hw_type == HW_TYPE_TRES), "Unsupported board type");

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

  // M2 bringup default: bit-exact pass-through config (cfg.enabled = 0)
  fsd_fw_init(&g_fw, &fw_hal, hw_type);

  // Bus 0 / 2 transceivers always on; bus 1 transceiver follows set_can_mode()
  current_board->enable_can_transceiver(1U, true);
  current_board->enable_can_transceiver(3U, true);
  can_silent = false;  // 500 kbps normal (ACKing) mode on every bus
  prev_harness_status = harness.status;
  can_bus_init();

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

  // Hardware IWDG (~500 ms) after all blocking init; kicked only by the 10 Hz tick
  fsd_iwdg_init();

  print("**** INTERRUPTS ON ****\n");
  enable_interrupts();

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

  return 0;
}
