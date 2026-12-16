#pragma once

#include "firmware/bsp/drivers/drivers.h"

uint32_t tx_buffer_overflow = 0;
uint32_t rx_buffer_overflow = 0;

can_health_t can_health[PANDA_CAN_CNT] = {{0}, {0}, {0}};

// fsd-hybrid: normal (ACKing, non-silent) mode on all buses from boot; set before can_init_all().
bool can_silent = false;
bool can_loopback = false;

// ********************* instantiate queues *********************
#define can_buffer(x, size) \
  static CANPacket_t elems_##x[size]; \
  extern can_ring can_##x; \
  can_ring can_##x = { .w_ptr = 0, .r_ptr = 0, .fifo_size = (size), .elems = (CANPacket_t *)&(elems_##x) };

#ifdef STM32F4
// Keep the shared 64-byte packet ABI within DOS RAM; classic CAN is drained at 100 Hz.
#define CAN_RX_BUFFER_SIZE 1024U
#define CAN_TX_BUFFER_SIZE 128U
#else
#define CAN_RX_BUFFER_SIZE 4096U
#define CAN_TX_BUFFER_SIZE 416U
#endif

#ifdef STM32H7
// ITCM RAM and DTCM RAM are the fastest for Cortex-M7 core access
__attribute__((section(".axisram"))) can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#else
can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#endif
can_buffer(tx3_q, CAN_TX_BUFFER_SIZE)

// FIXME:
// cppcheck-suppress misra-c2012-9.3
can_ring *can_queues[PANDA_CAN_CNT] = {&can_tx1_q, &can_tx2_q, &can_tx3_q};

// ********************* interrupt safe queue *********************
bool can_pop(can_ring *q, CANPacket_t *elem) {
  bool ret = false;

  ENTER_CRITICAL();
  if (q->w_ptr != q->r_ptr) {
    *elem = q->elems[q->r_ptr];
    if ((q->r_ptr + 1U) == q->fifo_size) {
      q->r_ptr = 0;
    } else {
      q->r_ptr += 1U;
    }
    ret = true;
  }
  EXIT_CRITICAL();

  return ret;
}

bool can_push(can_ring *q, const CANPacket_t *elem) {
  bool ret = false;
  uint32_t next_w_ptr;

  ENTER_CRITICAL();
  if ((q->w_ptr + 1U) == q->fifo_size) {
    next_w_ptr = 0;
  } else {
    next_w_ptr = q->w_ptr + 1U;
  }
  if (next_w_ptr != q->r_ptr) {
    q->elems[q->w_ptr] = *elem;
    q->w_ptr = next_w_ptr;
    ret = true;
  }
  EXIT_CRITICAL();
  // No print on overflow: this runs inside the CAN RX ISR and must stay O(1).
  return ret;
}

uint32_t can_slots_empty(const can_ring *q) {
  uint32_t ret = 0;

  ENTER_CRITICAL();
  if (q->w_ptr >= q->r_ptr) {
    ret = q->fifo_size - 1U - q->w_ptr + q->r_ptr;
  } else {
    ret = q->r_ptr - q->w_ptr - 1U;
  }
  EXIT_CRITICAL();

  return ret;
}

void can_clear(can_ring *q) {
  ENTER_CRITICAL();
  q->w_ptr = 0;
  q->r_ptr = 0;
  EXIT_CRITICAL();
  // handle TX buffer full with zero ECUs awake on the bus
  refresh_can_tx_slots_available();
}

// assign CAN numbering
// bus num: CAN Bus numbers in panda, sent to/from USB
//    Min: 0; Max: 127; Bit 7 marks message as receipt (bus 129 is receipt for but 1)
// cans: Look up MCU can interface from bus number
// can number: numeric lookup for MCU CAN interfaces (0 = CAN1, 1 = CAN2, etc);
// bus_lookup: Translates from 'can number' to 'bus number'.
// can_num_lookup: Translates from 'bus number' to 'can number'.
// forwarding bus: If >= 0, forward all messages from this bus to the specified bus.

// Helpers
// Panda:       Bus 0=CAN1   Bus 1=CAN2   Bus 2=CAN3
bus_config_t bus_config[PANDA_CAN_CNT] = {
  { .bus_lookup = 0U, .can_num_lookup = 0U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 1U, .can_num_lookup = 1U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 2U, .can_num_lookup = 2U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
};

// (Re)initialize one CAN controller; each blocking wait inside is bounded by CAN_INIT_TIMEOUT_MS
bool can_init_bus(uint8_t can_number) {
  bool ret = false;
  if (can_number < PANDA_CAN_CNT) {
    bus_config[can_number].canfd_enabled = false;
    #ifndef CANFD
      bus_config[can_number].can_data_speed = 0U;
    #endif
    can_clear(can_queues[can_number]);
    ret = can_init(can_number);
  }
  return ret;
}

// fsd-hybrid needs CAN1 and CAN3 (Bus 0 party / Bus 2 AP party in either harness orientation);
// CAN2 is still initialized but not required.
#define CAN_REQUIRED_MASK ((1U << 0) | (1U << 2))

// Returns true only if every required controller initialized cleanly
bool can_init_all(void) {
  uint8_t ok_mask = 0U;
  for (uint8_t i=0U; i < PANDA_CAN_CNT; i++) {
    ok_mask |= can_init_bus(i) ? (uint8_t)(1U << i) : 0U;
  }
  return (ok_mask & CAN_REQUIRED_MASK) == CAN_REQUIRED_MASK;
}

// Per-driver (bxcan.h / fdcan.h): cancel whatever sits in the controller's TX mailboxes / FIFO
bool can_abort_hw_tx(uint8_t can_number);

// Relay release: no forward may reach a bus once the split closes. Clears every software TX
// queue, then aborts the hardware TX state. Returns true only if every controller confirmed clear.
bool can_abort_all_tx(void) {
  bool all_ok = true;
  ENTER_CRITICAL();
  for (uint8_t i = 0U; i < PANDA_CAN_CNT; i++) {
    can_clear(can_queues[i]);
    if (!can_abort_hw_tx(i)) {
      all_ok = false;
    }
  }
  EXIT_CRITICAL();
  return all_ok;
}

void can_set_orientation(bool flipped) {
  bus_config[0].bus_lookup = flipped ? 2U : 0U;
  bus_config[0].can_num_lookup = flipped ? 2U : 0U;
  bus_config[2].bus_lookup = flipped ? 0U : 2U;
  bus_config[2].can_num_lookup = flipped ? 0U : 2U;
}

bool can_tx_check_min_slots_free(uint32_t min) {
  return
    (can_slots_empty(&can_tx1_q) >= min) &&
    (can_slots_empty(&can_tx2_q) >= min) &&
    (can_slots_empty(&can_tx3_q) >= min);
}

static uint8_t calculate_checksum(const uint8_t *dat, uint32_t len) {
  uint8_t checksum = 0U;
  for (uint32_t i = 0U; i < len; i++) {
    checksum ^= dat[i];
  }
  return checksum;
}

void can_set_checksum(CANPacket_t *packet) {
  packet->checksum = 0U;
  packet->checksum = calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet));
}

bool can_check_checksum(CANPacket_t *packet) {
  return (calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet)) == 0U);
}

bool can_send_internal(const CANPacket_t *to_push, uint8_t bus_number) {
  bool ok = false;
  bool supported_length = true;
#ifdef STM32F4
  supported_length = GET_LEN(to_push) <= 8U;
#endif
  if (supported_length && (bus_number < PANDA_CAN_CNT)) {
    ok = can_push(can_queues[bus_number], to_push);
    tx_buffer_overflow += ok ? 0U : 1U;
    can_health[CAN_NUM_FROM_BUS_NUM(bus_number)].total_fwd_cnt += ok ? 1U : 0U;
    process_can(CAN_NUM_FROM_BUS_NUM(bus_number));
  }
  return ok;
}

bool can_mirror_push(const CANPacket_t *pkt) {
  const bool ok = can_push(&can_rx_q, pkt);
  rx_buffer_overflow += ok ? 0U : 1U;
  return ok;
}

bool is_speed_valid(uint32_t speed, const uint32_t *all_speeds, uint8_t len) {
  bool ret = false;
  for (uint8_t i = 0U; i < len; i++) {
    if (all_speeds[i] == speed) {
      ret = true;
    }
  }
  return ret;
}
