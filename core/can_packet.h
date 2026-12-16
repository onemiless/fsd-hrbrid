#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Logical CAN bus numbering matching Comma Panda + Tesla Harness */
#define FSD_BUS_PARTY 0U     /* Vehicle actuators: EPAS, DI, ESP, UI */
#define FSD_BUS_VEHICLE 1U   /* Optional Vehicle / CH CAN */
#define FSD_BUS_AP_PARTY 2U  /* OEM Autopilot / HW4 FSD computer */
#define FSD_BUS_DROP (-1)

typedef struct {
  uint16_t addr;
  uint8_t bus;
  uint8_t len;
  uint8_t extended;
  uint8_t data[8];
  uint32_t ts_us;
} FsdCanPacket;

static inline uint32_t fsd_elapsed_us(uint32_t now_us, uint32_t prev_us) {
  return (uint32_t)(now_us - prev_us);
}

static inline float fsd_clampf(float val, float lo, float hi) {
  if (val < lo) {
    return lo;
  }
  if (val > hi) {
    return hi;
  }
  return val;
}

static inline int32_t fsd_clampi(int32_t val, int32_t lo, int32_t hi) {
  if (val < lo) {
    return lo;
  }
  if (val > hi) {
    return hi;
  }
  return val;
}

static inline float fsd_apply_deadzonef(float val, float deadzone) {
  if (val > deadzone) {
    return val - deadzone;
  }
  if (val < -deadzone) {
    return val + deadzone;
  }
  return 0.0f;
}
