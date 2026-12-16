#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Standalone Panda USB/SPI CAN wire packet (standard Panda wire packet layout).
 *
 * Byte layout (little-endian, identical to Panda comms_can_read framing):
 *   byte 0     : DLC[7:4] | bus[3:1] | fd[0]
 *   bytes 1..4 : (addr << 3) | (extended << 2) | (returned << 1) | rejected
 *   byte 5     : checksum = XOR of header bytes 0..5 (with checksum = 0) and payload
 *   bytes 6..  : payload, GET_LEN(pkt) bytes (classic CAN <= 8, CAN-FD <= 64)
 * Only CANPACKET_HEAD_SIZE + GET_LEN(pkt) bytes go on the wire; sizeof() is 72 for alignment.
 *
 * `meta` lives in the trailing alignment padding (offset 70): firmware-internal per-frame
 * flags that never reach the USB/SPI wire and are not covered by the XOR checksum.
 *   CAN_META_BRS: received with CAN-FD bit-rate switch; a forward of it is sent with BRS.
 *   CAN_META_RTR: remote frame (no payload); never decoded by core/, forwarded as RTR.
 */
#define CANPACKET_HEAD_SIZE 6U
#define CANPACKET_DATA_SIZE_MAX 64U

#if defined(STM32H7)
#define CANFD
#endif

typedef struct {
  unsigned int fd : 1;
  unsigned int bus : 3;
  unsigned int data_len_code : 4;
  unsigned int rejected : 1;
  unsigned int returned : 1;
  unsigned int extended : 1;
  unsigned int addr : 29;
  unsigned char checksum;
  unsigned char data[CANPACKET_DATA_SIZE_MAX];
  unsigned char meta; /* CAN_META_*; internal only, never on the wire */
} __attribute__((packed, aligned(4))) CANPacket_t;

#define CAN_META_BRS 0x01U
#define CAN_META_RTR 0x02U
#define CAN_CLASSIC_MAX_DLC 8U

typedef char can_wire_size_check[(sizeof(CANPacket_t) == 72U) ? 1 : -1];

static const unsigned char dlc_to_len[16] = {0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

#define GET_BUS(msg) ((msg)->bus)
#define GET_LEN(msg) (dlc_to_len[(msg)->data_len_code])
#define GET_ADDR(msg) ((msg)->addr)

/* Smallest DLC whose length covers len bytes (len <= 64) */
static inline uint8_t can_wire_len_to_dlc(uint8_t len) {
  uint8_t dlc = 0U;
  while ((dlc < 15U) && (dlc_to_len[dlc] < len)) {
    dlc++;
  }
  return dlc;
}

static inline uint8_t can_wire_xor(const CANPacket_t *pkt) {
  const uint8_t *raw = (const uint8_t *)pkt;
  const uint32_t n = CANPACKET_HEAD_SIZE + (uint32_t)GET_LEN(pkt);
  uint8_t x = 0U;
  for (uint32_t i = 0U; i < n; i++) {
    x ^= raw[i];
  }
  return x;
}

static inline void can_wire_set_checksum(CANPacket_t *pkt) {
  pkt->checksum = 0U;
  pkt->checksum = can_wire_xor(pkt);
}

static inline bool can_wire_check_checksum(const CANPacket_t *pkt) {
  return can_wire_xor(pkt) == 0U;
}
