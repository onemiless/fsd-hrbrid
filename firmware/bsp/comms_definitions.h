#pragma once

typedef struct {
  uint8_t request;
  uint16_t param1;
  uint16_t param2;
  uint16_t length;
} __attribute__((packed)) ControlPacket_t;

// Host transports; each keeps its own chunk reassembly / staging state (Tres runs both at once)
#define COMMS_TRANSPORT_USB 0U
#define COMMS_TRANSPORT_SPI 1U
#define COMMS_TRANSPORT_CNT 2U

int comms_control_handler(ControlPacket_t *req, uint8_t *resp, uint8_t transport);
void comms_endpoint2_write(const uint8_t *data, uint32_t len);
void comms_can_write(const uint8_t *data, uint32_t len);
int comms_can_read(uint8_t *data, uint32_t max_len, uint8_t transport);
void comms_can_reset(uint8_t transport);
