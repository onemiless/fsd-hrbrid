#pragma once

/*
  CAN transactions to and from the host come in the form of
  a certain number of CANPacket_t. The transaction is split
  into multiple transfers or chunks.

  CAN packet byte layout (wire format used by comms_can_{read,write}):
  +--------+--------+--------+--------+--------+--------+--------+------------------------------+
  | byte 0 | byte 1 | byte 2 | byte 3 | byte 4 | byte 5 | byte 6 | ... byte 13 / byte 69        |
  +--------+--------+--------+--------+--------+--------+--------+------------------------------+
  | DLC    | addr   | addr   | addr   | flags  | cksum  | data0  | ... data7 / data63           |
  | bus    |        |        |        |        |        |        | (classic CAN / CAN FD)       |
  | fd     |        |        |        |        |        |        |                              |
  +--------+--------+--------+--------+--------+--------+--------+------------------------------+
  Byte/bit fields:
    byte 0: DLC[7:4], bus[3:1], fd[0]
    bytes 1..4: (addr << 3) | (extended << 2) | (returned << 1) | rejected
    byte 5: checksum = XOR(header[0..4] + payload)
    bytes 6..13 (classic CAN, up to 8 bytes) / bytes 6..69 (CAN FD, up to 64 bytes): payload

  USB/SPI transfer chunking used by this file:
  +--------------------------------------------+   ...   +--------------------------------------------+
  | transport chunk 0                          |         | transport chunk N                          |
  +--------------------------------------------+         +--------------------------------------------+
  | concatenated CANPacket_t bytes             |         | continuation and/or next CANPacket_t bytes |
  | (no per-64-byte counter/header in protocol)|         |                                            |
  +--------------------------------------------+         +--------------------------------------------+

  * comms_can_read outputs this buffer in chunks of a specified length.
    chunks are always the given length, except the last one.
  * host CAN writes (comms_can_write) are permanently rejected in fsd-hybrid.
  * both functions maintain an overflow buffer for a partial CANPacket_t that
    spans multiple transfers/chunks.
  * the overflow buffers are reset by a dedicated control transfer handler,
    which is sent by the host on each start of a connection.
  * fsd-hybrid: USB and SPI each own a separate overflow buffer, so concurrent
    reads on both transports never splice each other's partial packets.
    0xC0 resets only the buffer of the transport it arrived on.
*/

typedef struct {
  uint32_t ptr;
  uint32_t tail_size;
  uint8_t data[72];
} asm_buffer;

static asm_buffer can_read_buffers[COMMS_TRANSPORT_CNT];

/* Strict per-call packet cap so even 0-DLC (6-byte) frames bound ISR copy time */
#define COMMS_CAN_READ_MAX_PKTS 64U

int comms_can_read(uint8_t *data, uint32_t max_len, uint8_t transport) {
  uint32_t pos = 0U;
  uint32_t pkts = 0U;
  if (transport >= COMMS_TRANSPORT_CNT) {
    return 0;
  }
  asm_buffer *const rb = &can_read_buffers[transport];

  // Send tail of previous message if it is in buffer (counted toward COMMS_CAN_READ_MAX_PKTS)
  if (rb->ptr > 0U) {
    uint32_t overflow_len = MIN(max_len - pos, rb->ptr);
    (void)memcpy(&data[pos], rb->data, overflow_len);
    pos += overflow_len;
    (void)memcpy(rb->data, &rb->data[overflow_len], rb->ptr - overflow_len);
    rb->ptr -= overflow_len;
    pkts++;
  }

  if (rb->ptr == 0U) {
    // Fill rest of buffer with new data (bounded by both byte count and packet count)
    CANPacket_t can_packet;
    while ((pos < max_len) && (pkts < COMMS_CAN_READ_MAX_PKTS) && can_pop(&can_rx_q, &can_packet)) {
      pkts++;
      uint32_t pckt_len = CANPACKET_HEAD_SIZE + dlc_to_len[can_packet.data_len_code];
      if ((pos + pckt_len) <= max_len) {
        (void)memcpy(&data[pos], (uint8_t*)&can_packet, pckt_len);
        pos += pckt_len;
      } else {
        (void)memcpy(&data[pos], (uint8_t*)&can_packet, max_len - pos);
        rb->ptr += pckt_len - (max_len - pos);
        // cppcheck-suppress objectIndex
        (void)memcpy(rb->data, &((uint8_t*)&can_packet)[(max_len - pos)], rb->ptr);
        pos = max_len;
      }
    }
  }

  return pos;
}

// fsd-hybrid: comms_can_write() lives in firmware/app/main.c and permanently rejects host CAN TX.

void comms_can_reset(uint8_t transport) {
  if (transport < COMMS_TRANSPORT_CNT) {
    can_read_buffers[transport].ptr = 0U;
    can_read_buffers[transport].tail_size = 0U;
  }
}

// TODO: make this more general!
void refresh_can_tx_slots_available(void) {
  if (can_tx_check_min_slots_free(MAX_CAN_MSGS_PER_USB_BULK_TRANSFER)) {
    can_tx_comms_resume_usb();
  }
  if (can_tx_check_min_slots_free(MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER)) {
    can_tx_comms_resume_spi();
  }
}
