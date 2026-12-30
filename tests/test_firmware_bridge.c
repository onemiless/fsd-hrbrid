#include "tests/test_helpers.h"

#include "firmware/app/hw_iwdg.h"
#include "firmware/app/hybrid_bridge.h"

/* ------------------------------------------------------------------ mock HAL */

#define HARNESS_NORMAL 1U
#define MIRROR_LOG_CAP 8U

typedef struct {
  bool relay;
  bool relay_readback_broken;
  uint32_t relay_set_calls;
  uint32_t relay_release_calls;

  uint32_t tx_cnt;
  bool tx_fail;
  bool vehicle_tx_busy;
  bool allow_vehicle_without_relay;
  uint32_t tx_pending;      /* frames queued / in TX mailboxes, not yet on the wire */
  uint32_t abort_calls;
  uint32_t aborted_frames;
  CANPacket_t last_tx;
  uint8_t last_tx_bus;
  CANPacket_t last_tx_488;
  uint32_t tx_488_cnt;

  uint32_t mirror_cnt;
  bool mirror_fail;
  CANPacket_t mirror_log[MIRROR_LOG_CAP];

  uint32_t mirror_reset_calls;
  uint8_t mirror_reset_transport;
  uint32_t mirror_clear_calls;
  uint8_t fan_pct;
  uint32_t fan_calls;
  uint32_t bootkick_calls;
  uint32_t bootkick_ping_true;
  bool bootkick_last_ign;
  uint32_t dfu_calls;
  uint8_t dfu_mode;
  uint32_t reset_calls;
} MockHw;

static MockHw hw;

static void m_set_relay(bool intercept) {
  hw.relay_set_calls++;
  if (hw.relay && !intercept) {
    hw.relay_release_calls++;
  }
  hw.relay = intercept;
}
static bool m_relay_driven(void) { return hw.relay && !hw.relay_readback_broken; }
static bool vehicle_fail;
static bool m_cancel_vehicle(void) { return !vehicle_fail; }
static bool vehicle_stuck;
static bool m_vehicle_ready(void) { return !vehicle_stuck; }
static bool m_vehicle_tx_busy(void) { return hw.vehicle_tx_busy; }
static bool m_vehicle_bus(bool enabled) {
  ASSERT_TRUE(enabled == hw.relay || hw.allow_vehicle_without_relay);
  return !vehicle_fail;
}
static bool m_can_tx(const CANPacket_t *pkt, uint8_t bus) {
  if (hw.tx_fail) {
    return false;
  }
  hw.tx_cnt++;
  hw.tx_pending++;
  hw.last_tx = *pkt;
  hw.last_tx_bus = bus;
  if ((pkt->addr == FSD_CAN_ID_DAS_STEERING_CTRL) && (pkt->extended == 0U)) {
    hw.last_tx_488 = *pkt;
    hw.tx_488_cnt++;
  }
  return true;
}
static bool m_can_mirror(const CANPacket_t *pkt) {
  if (hw.mirror_fail) {
    return false;
  }
  hw.mirror_log[hw.mirror_cnt % MIRROR_LOG_CAP] = *pkt;
  hw.mirror_cnt++;
  return true;
}
static void m_can_abort_tx(void) {
  hw.abort_calls++;
  hw.aborted_frames += hw.tx_pending;
  hw.tx_pending = 0U;
}
static void m_mirror_reset_asm(uint8_t transport) {
  hw.mirror_reset_calls++;
  hw.mirror_reset_transport = transport;
}
static void m_mirror_clear(void) { hw.mirror_clear_calls++; }
static void m_set_fan_pwm(uint8_t pct) { hw.fan_pct = pct; hw.fan_calls++; }
static uint16_t m_read_fan_rpm(void) { return 4321U; }
static uint32_t m_read_can_health(uint8_t bus, uint8_t *out, uint32_t max_len) {
  ASSERT_EQ(max_len, 64U);
  memset(out, 0xA0U + bus, 64U);
  return 64U;
}
static void m_read_uid(uint8_t *out) {
  for (uint8_t i = 0U; i < FSD_FW_UID_LEN; i++) {
    out[i] = (uint8_t)(0x10U + i);
  }
}
static void m_bootkick(bool ignition, bool recent_host_ping) {
  hw.bootkick_calls++;
  hw.bootkick_last_ign = ignition;
  hw.bootkick_ping_true += recent_host_ping ? 1U : 0U;
}
static void m_enter_dfu(uint8_t mode) { hw.dfu_calls++; hw.dfu_mode = mode; }
static void m_mcu_reset(void) { hw.reset_calls++; }

static const FsdFwHal mock_hal = {
  .set_relay = m_set_relay,
  .relay_driven = m_relay_driven,
  .can_tx = m_can_tx,
  .vehicle_bus = m_vehicle_bus,
  .vehicle_ready = m_vehicle_ready,
  .vehicle_tx_busy = m_vehicle_tx_busy,
  .cancel_vehicle = m_cancel_vehicle,
  .can_abort_tx = m_can_abort_tx,
  .can_mirror = m_can_mirror,
  .mirror_reset_asm = m_mirror_reset_asm,
  .mirror_clear = m_mirror_clear,
  .set_fan_pwm = m_set_fan_pwm,
  .read_fan_rpm = m_read_fan_rpm,
  .read_can_health = m_read_can_health,
  .read_uid = m_read_uid,
  .bootkick = m_bootkick,
  .enter_dfu = m_enter_dfu,
  .mcu_reset = m_mcu_reset,
};

static void fw_reset(FsdFw *fw, uint8_t hw_type) {
  memset(&hw, 0, sizeof(hw));
  fsd_fw_init(fw, &mock_hal, hw_type);
#if FSD_DEFAULT_COOP_ENABLED
  /* Legacy suites assume the M2a pass-through boot; test_m3_default_boot_parked_toggle covers the M3 boot */
  const FsdHybridConfig pt = fsd_config_default_passthrough();
  fsd_hybrid_init(&fw->ctx, &pt);
  fw->cfg_stage = fw->ctx.cfg;
  fw->allow_m3_coop = false;
#endif
}

/* ------------------------------------------------------------------ bus sim through the bridge */

static CANPacket_t to_wire(const FsdCanPacket *p) {
  CANPacket_t w;
  memset(&w, 0, sizeof(w));
  w.bus = p->bus;
  w.addr = p->addr;
  w.extended = (p->extended != 0U) ? 1U : 0U;
  w.data_len_code = can_wire_len_to_dlc(p->len);
  memcpy(w.data, p->data, p->len);
  can_wire_set_checksum(&w);
  return w;
}

static FsdCanPacket from_wire(const CANPacket_t *w) {
  FsdCanPacket p = {0};
  p.addr = (uint16_t)w->addr;
  p.bus = (uint8_t)w->bus;
  p.len = GET_LEN(w);
  p.extended = (uint8_t)w->extended;
  memcpy(p.data, w->data, p.len);
  return p;
}

static void fw_rx(FsdFw *fw, const FsdCanPacket *p) {
  const CANPacket_t w = to_wire(p);
  fsd_fw_on_can_rx(fw, &w, p->ts_us);
}

typedef struct {
  float v;
  float sas;
  float torque;
  uint8_t hands_on;
  uint8_t eac;
  uint8_t ap;
  uint8_t cruise;
  uint8_t acc;
  uint8_t gear;
  float fsd_angle;
  uint8_t ctrl;
  uint8_t skip; /* SKIP_* frames left out of this cycle */
} Cycle;

#define SKIP_39B (1U << 0)
#define SKIP_488 (1U << 1)
#define SKIP_286 (1U << 2)

static const Cycle CYC_IDLE_DRIVE = {20.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, FSD_AP_AVAILABLE, 1U, 0U,
                                     FSD_GEAR_D, 0.0f, 0U, 0U};
static const Cycle CYC_PARKED = {0.0f, 0.0f, 0.0f, 0U, FSD_EAC_AVAILABLE, FSD_AP_AVAILABLE, 1U, 0U,
                                 FSD_GEAR_P, 0.0f, FSD_STEER_CTRL_NONE, 0U};

/* Same frame set and order as sim_feed_healthy_cycle(), routed through fsd_fw_on_can_rx() */
static FsdCanPacket fw_cycle(FsdFw *fw, TestBusSim *sim, const Cycle *c) {
  sim->now_us += 20000U;
  const FsdCanPacket marker = {.addr = FSD_CAN_ID_DAS_REDUNDANT_BRK, .bus = FSD_BUS_AP_PARTY, .len = 8U,
                               .ts_us = sim->now_us};
  fw_rx(fw, &marker);
  FsdCanPacket p;
  p = make_0x221(3U, sim->cnt_221++ & 0x0FU, sim->now_us); fw_rx(fw, &p);
  p = make_0x118(c->gear, sim->cnt_118++ & 0x0FU, sim->now_us); fw_rx(fw, &p);
  p = make_0x257(c->v, false, sim->cnt_257++ & 0x0FU, sim->now_us); fw_rx(fw, &p);
  p = make_0x155(c->v, true, c->v <= 0.05f, sim->cnt_155++ & 0x0FU, sim->now_us); fw_rx(fw, &p);
  p = make_0x145(1U, sim->cnt_145++ & 0x0FU, sim->now_us); fw_rx(fw, &p);
  p = make_0x286(c->cruise, 0U, sim->cnt_286++ & 0x0FU, sim->now_us);
  if ((c->skip & SKIP_286) == 0U) { fw_rx(fw, &p); }
  p = make_0x370(c->sas, c->torque, c->hands_on, c->eac, 0U, false, true, sim->cnt_370++ & 0x0FU, sim->now_us);
  fw_rx(fw, &p);
  p = make_0x2b9(90.0f, c->acc, 0U, -0.5f, 0.5f, sim->cnt_2b9++ & 0x07U, sim->now_us); fw_rx(fw, &p);
  if ((c->skip & SKIP_39B) == 0U) {
    p = make_0x39b(c->ap, 0U, 0U, 0U, 0U, 80U, sim->cnt_39b++ & 0x0FU, sim->now_us);
    fw_rx(fw, &p);
  }
  p = make_0x488(c->fsd_angle, c->ctrl, true, 0U, sim->cnt_488++ & 0x0FU, sim->now_us);
  if ((c->skip & SKIP_488) == 0U) { fw_rx(fw, &p); }
  return p;
}

static void fw_tick(FsdFw *fw, const TestBusSim *sim) {
  fsd_fw_tick_10hz(fw, sim->now_us, HARNESS_NORMAL, true, true, 13800U);
}

/* 50 Hz frames with a 10 Hz supervisor tick */
static void fw_run(FsdFw *fw, TestBusSim *sim, const Cycle *c, int cycles) {
  for (int i = 0; i < cycles; i++) {
    (void)fw_cycle(fw, sim, c);
    if ((i % 5) == 4) {
      fw_tick(fw, sim);
    }
  }
}

static void fw_arm(FsdFw *fw, TestBusSim *sim, float v) {
  Cycle c = CYC_IDLE_DRIVE;
  c.v = v;
  fw_run(fw, sim, &c, 46);
  fw_tick(fw, sim);
  ASSERT_EQ(fw->ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(fw->relay_engaged);
  ASSERT_TRUE(hw.relay);
  ASSERT_TRUE(fw->ctx.intercept_settled);
  ASSERT_TRUE(fw->ctx.last_tx_angle_valid);
}

static uint32_t ctrl_on(FsdFw *fw, uint8_t transport, uint8_t req, uint16_t p1, uint16_t p2, uint8_t *resp,
                        uint32_t now_us) {
  memset(resp, 0xEE, FSD_FW_CTRL_MAX_RESP);
  const uint32_t n = fsd_fw_on_host_control(fw, transport, req, p1, p2, resp, now_us);
  ASSERT_TRUE(n <= FSD_FW_CTRL_MAX_RESP);
  return n;
}

static uint32_t ctrl(FsdFw *fw, uint8_t req, uint16_t p1, uint16_t p2, uint8_t *resp, uint32_t now_us) {
  return ctrl_on(fw, FSD_FW_TRANSPORT_USB, req, p1, p2, resp, now_us);
}

static uint32_t rd_u32(const uint8_t *b) {
  return (uint32_t)b[0] | ((uint32_t)b[1] << 8U) | ((uint32_t)b[2] << 16U) | ((uint32_t)b[3] << 24U);
}

/* ------------------------------------------------------------------ tests */

static void test_can_wire_layout(void) {
  CANPacket_t w;
  memset(&w, 0, sizeof(w));
  ASSERT_EQ(sizeof(CANPacket_t), 72U);
  ASSERT_EQ(offsetof(CANPacket_t, checksum), 5U);
  ASSERT_EQ(offsetof(CANPacket_t, data), 6U);
  w.fd = 1U;
  w.bus = 2U;
  w.data_len_code = 8U;
  w.addr = FSD_CAN_ID_DAS_STEERING_CTRL;
  w.returned = 1U;
  w.data[0] = 0x11U;
  const uint8_t *raw = (const uint8_t *)&w;
  ASSERT_EQ(raw[0], 0x85U);                      /* DLC[7:4] | bus[3:1] | fd[0] */
  ASSERT_EQ(rd_u32(&raw[1]), (0x488U << 3U) | (1U << 1U)); /* addr<<3 | ext<<2 | returned<<1 | rejected */
  w.extended = 1U;
  w.rejected = 1U;
  ASSERT_EQ(rd_u32(&raw[1]), (0x488U << 3U) | (1U << 2U) | (1U << 1U) | 1U);
  can_wire_set_checksum(&w);
  ASSERT_TRUE(can_wire_check_checksum(&w));
  w.data[7] ^= 0x01U;
  ASSERT_TRUE(!can_wire_check_checksum(&w));
  ASSERT_EQ(can_wire_len_to_dlc(8U), 8U);
  ASSERT_EQ(can_wire_len_to_dlc(12U), 9U);
  ASSERT_EQ(can_wire_len_to_dlc(64U), 15U);
  fsd_iwdg_init(); /* host no-op stubs */
  fsd_iwdg_kick();
}

/* 1. Default M2 bringup boots bit-exact pass-through */
static void test_default_m2_passthrough_bit_exact(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  ASSERT_EQ(fw.ctx.cfg.enabled, 0U);
  ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
  ASSERT_EQ(fw.ctx.fault_mask, FSD_FAULT_NONE);
  ASSERT_TRUE(!fw.relay_engaged);

  /* Relay closed while arming: frames are only mirrored, never forwarded */
  (void)fw_cycle(&fw, &sim, &CYC_IDLE_DRIVE);
  ASSERT_EQ(hw.tx_cnt, 0U);
  ASSERT_EQ(hw.mirror_cnt, 11U);

  fw_arm(&fw, &sim, 22.0f);

  /* Active FSD + 1.8 Nm driver torque (would modify under M3) stays bit-exact */
  const Cycle c = {22.0f, 3.0f, 1.8f, 1U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U, FSD_GEAR_D, 3.0f,
                   FSD_STEER_CTRL_FSD, 0U};
  const uint32_t rx0_before = fw.can_rx_cnt[FSD_BUS_PARTY];
  const uint32_t fwd0_before = fw.can_fwd_cnt[FSD_BUS_PARTY];
  for (int i = 0; i < 30; i++) {
    const uint32_t mirrors_before = hw.mirror_cnt;
    const uint32_t tx_before = hw.tx_cnt;
    const FsdCanPacket sent = fw_cycle(&fw, &sim, &c);
    ASSERT_EQ(hw.tx_cnt - tx_before, 11U);      /* every frame routed across the split relay */
    ASSERT_EQ(hw.mirror_cnt - mirrors_before, 11U); /* rx mirrored, no modified-TX receipts */
    ASSERT_EQ(hw.last_tx_bus, FSD_BUS_PARTY);
    ASSERT_EQ(hw.last_tx_488.bus, FSD_BUS_PARTY);
    ASSERT_EQ(memcmp(hw.last_tx_488.data, sent.data, 4U), 0);
    ASSERT_TRUE(can_wire_check_checksum(&hw.last_tx_488));
    ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
  }
  /* Bus 0 frames route to bus 2 */
  const FsdCanPacket p257 = make_0x257(22.0f, false, sim.cnt_257++ & 0x0FU, sim.now_us);
  fw_rx(&fw, &p257);
  ASSERT_EQ(hw.last_tx_bus, FSD_BUS_AP_PARTY);
  ASSERT_EQ(memcmp(hw.last_tx.data, p257.data, 8U), 0);
  ASSERT_EQ(fw.can_rx_cnt[FSD_BUS_PARTY] - rx0_before, (30U * 7U) + 1U);
  ASSERT_EQ(fw.can_fwd_cnt[FSD_BUS_PARTY] - fwd0_before, (30U * 7U) + 1U);
}

/* 2. M3 Modify-on-Forward through the CAN RX hook with recomputed Tesla + wire checksums */
static void test_m3_modify_on_forward_in_rx_hook(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  const FsdHybridConfig m3 = fsd_config_default_m3();
  fsd_hybrid_init(&fw.ctx, &m3); /* test-only: skip the parked config upload */
  fw_arm(&fw, &sim, 25.0f);

  const Cycle c = {25.0f, 2.0f, 1.8f, 1U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U, FSD_GEAR_D, 2.0f,
                   FSD_STEER_CTRL_FSD, 0U};
  int modified_frames = 0;
  for (int i = 0; i < 30; i++) {
    const uint32_t mirrors_before = hw.mirror_cnt;
    const FsdCanPacket sent = fw_cycle(&fw, &sim, &c);
    ASSERT_EQ(fw.ctx.state, HYBRID_STATE_COOP_ACTIVE);
    const CANPacket_t *tx = &hw.last_tx_488;
    ASSERT_EQ(tx->bus, FSD_BUS_PARTY);
    ASSERT_EQ(tx->returned, 0U);
    ASSERT_TRUE(can_wire_check_checksum(tx));
    const FsdCanPacket out = from_wire(tx);
    ASSERT_TRUE(fsd_tesla_verify_checksum(&out));
    FsdSteeringControlMsg sc = {0};
    ASSERT_TRUE(fsd_decode_steering_control(&out, FSD_STEER_PROTO_THREE_BIT, &sc));
    ASSERT_EQ(sc.logical_ctrl_type, FSD_STEER_CTRL_FSD);
    ASSERT_EQ(sc.counter, sent.data[2] & 0x0FU);
    if (memcmp(tx->data, sent.data, 4U) != 0) {
      modified_frames++;
      /* rx frame + modified TX receipt; the original OEM bytes are what got mirrored first */
      ASSERT_EQ(hw.mirror_cnt - mirrors_before, 12U);
      const CANPacket_t *orig = &hw.mirror_log[(hw.mirror_cnt - 2U) % MIRROR_LOG_CAP];
      const CANPacket_t *rcpt = &hw.mirror_log[(hw.mirror_cnt - 1U) % MIRROR_LOG_CAP];
      ASSERT_EQ(orig->bus, FSD_BUS_AP_PARTY);
      ASSERT_EQ(memcmp(orig->data, sent.data, 4U), 0);
      ASSERT_EQ(rcpt->returned, 1U);
      ASSERT_EQ(rcpt->bus, FSD_BUS_PARTY);
      ASSERT_EQ(memcmp(rcpt->data, tx->data, 4U), 0);
      ASSERT_TRUE(can_wire_check_checksum(rcpt));
    }
  }
  ASSERT_TRUE(modified_frames >= 25);

  /* CAN-FD frames are never interpreted and route untouched 2 -> 0 */
  CANPacket_t fd;
  memset(&fd, 0, sizeof(fd));
  fd.fd = 1U;
  fd.bus = FSD_BUS_AP_PARTY;
  fd.addr = FSD_CAN_ID_DAS_STEERING_CTRL;
  fd.data_len_code = can_wire_len_to_dlc(12U);
  for (uint8_t i = 0U; i < 12U; i++) {
    fd.data[i] = (uint8_t)(0x30U + i);
  }
  can_wire_set_checksum(&fd);
  fsd_fw_on_can_rx(&fw, &fd, sim.now_us);
  ASSERT_EQ(hw.last_tx.fd, 1U);
  ASSERT_EQ(hw.last_tx_bus, FSD_BUS_PARTY);
  ASSERT_EQ(GET_LEN(&hw.last_tx), 12U);
  ASSERT_EQ(memcmp(hw.last_tx.data, fd.data, 12U), 0);
  ASSERT_TRUE(can_wire_check_checksum(&hw.last_tx));

  /* TX queue full: the first failed forward latches bypass; the rest are mirror-only, never block */
  hw.tx_fail = true;
  hw.mirror_fail = true;
  (void)fw_cycle(&fw, &sim, &c);
  ASSERT_EQ(fw.tx_overflow_cnt, 1U);
  ASSERT_TRUE((fw.ctx.fault_mask & FSD_FAULT_FWD_TX_FAILURE) != 0U);
  ASSERT_TRUE(!hw.relay);
  ASSERT_TRUE(fw.rx_overflow_cnt >= 11U);
}

/* 3. Immediate in-ISR relay release on fault + relay malfunction propagation */
static void test_isr_relay_release_and_relay_malfunction(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  fw_arm(&fw, &sim, 20.0f);

  /* EPAS EAC fault inside the CAN RX ISR: hardware relay drops before the next tick */
  const uint32_t tx_before = hw.tx_cnt;
  sim.now_us += 20000U;
  const FsdCanPacket p370 = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_FAULT, 0U, false, true,
                                       sim.cnt_370++ & 0x0FU, sim.now_us);
  fw_rx(&fw, &p370);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE((fw.ctx.fault_mask & FSD_FAULT_EPAS_FAULT) != 0U);
  ASSERT_TRUE(!hw.relay);
  ASSERT_TRUE(!fw.relay_engaged);
  ASSERT_EQ(fw.relay_isr_drop_cnt, 1U);
  ASSERT_EQ(hw.tx_cnt, tx_before); /* faulting frame itself is not forwarded */
  /* Later frames: relay closed -> mirror only */
  const Cycle idle = CYC_IDLE_DRIVE;
  (void)fw_cycle(&fw, &sim, &idle);
  ASSERT_EQ(hw.tx_cnt, tx_before);
  fw_tick(&fw, &sim);
  ASSERT_TRUE(!hw.relay);

  /* OEM AP fault also drops immediately in-ISR */
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  memset(&sim, 0, sizeof(sim));
  fw_arm(&fw, &sim, 20.0f);
  sim.now_us += 20000U;
  const FsdCanPacket p39b = make_0x39b(FSD_AP_FAULT, 0U, 0U, 0U, 0U, 80U, sim.cnt_39b++ & 0x0FU, sim.now_us);
  fw_rx(&fw, &p39b);
  ASSERT_TRUE((fw.ctx.fault_mask & FSD_FAULT_OEM_AP_FAULT) != 0U);
  ASSERT_TRUE(!hw.relay);
  ASSERT_EQ(fw.relay_isr_drop_cnt, 1U);

  /* Relay malfunction: OEM 0x488 observed on the party bus while split */
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  memset(&sim, 0, sizeof(sim));
  fw_arm(&fw, &sim, 20.0f);
  sim.now_us += FSD_FW_RELAY_SETTLE_US;
  FsdCanPacket leak = make_0x488(0.0f, 0U, true, 0U, 3U, sim.now_us);
  leak.bus = FSD_BUS_PARTY;
  fw_rx(&fw, &leak);
  ASSERT_TRUE((fw.ctx.fault_mask & FSD_FAULT_RELAY_MALFUNCTION) != 0U);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE(!hw.relay);
  ASSERT_EQ(fw.relay_malfunction_cnt, 1U);
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  ASSERT_EQ(ctrl(&fw, FSD_REQ_STATUS_READ, 0U, 0U, resp, sim.now_us), 64U);
  FsdFwStatusV1 st;
  memcpy(&st, resp, sizeof(st));
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_RELAY_MALFUNCTION) != 0U);
  ASSERT_EQ(st.relay_driven, 0U);

  /* ...but not inside the settle window right after the split (frames in flight) */
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  memset(&sim, 0, sizeof(sim));
  for (int i = 0; (i < 400) && !fw.relay_engaged; i++) {
    (void)fw_cycle(&fw, &sim, &CYC_IDLE_DRIVE);
    if ((i % 5) == 4) {
      fw_tick(&fw, &sim);
    }
  }
  ASSERT_TRUE(fw.relay_engaged && !fw.relay_settled);
  leak.ts_us = fw.relay_engaged_ts_us + 1000U;
  fw_rx(&fw, &leak);
  ASSERT_EQ(fw.relay_malfunction_cnt, 0U);
  ASSERT_TRUE(hw.relay);

  /* Relay readback disagrees with the command -> RELAY_MALFUNCTION at the tick */
  hw.relay_readback_broken = true;
  sim.now_us += 100000U;
  fw_tick(&fw, &sim);
  ASSERT_TRUE((fw.ctx.fault_mask & FSD_FAULT_RELAY_MALFUNCTION) != 0U);
  ASSERT_TRUE(!hw.relay);
}

/* 4. Full 845 isolation */
static void test_845_isolation(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  fw_arm(&fw, &sim, 22.0f);
  const Cycle drive = {22.0f, 1.0f, 0.0f, 2U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U, FSD_GEAR_D, 1.0f,
                       FSD_STEER_CTRL_FSD, 0U};
  (void)fw_cycle(&fw, &sim, &drive);

  /* Host CAN TX is permanently rejected and never reaches a TX queue */
  const uint32_t tx_before = hw.tx_cnt;
  const uint8_t junk[16] = {0x80U, 0x40U, 0x24U, 0U, 0U, 0U, 1U, 2U, 3U, 4U};
  ASSERT_EQ(fsd_fw_on_host_can_write(&fw, junk, sizeof(junk), sim.now_us), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(hw.tx_cnt, tx_before);
  uint32_t rejected = fw.ctx.host_stats.rejected_cnt;
  ASSERT_EQ(rejected, 1U);

  /* Dangerous Panda requests: counted 1-byte DISABLED_IN_ROUTE1, no side effects */
  const uint8_t banned[] = {FSD_REQ_DEBUG_RELAY, FSD_REQ_OBD_MUX, FSD_REQ_SET_SAFETY_MODE, FSD_REQ_SET_BITRATE,
                            FSD_REQ_ALT_EXPERIENCE, FSD_REQ_LOOPBACK, FSD_REQ_POWER_SAVE,
                            FSD_REQ_TX_WHITELIST_A, FSD_REQ_TX_WHITELIST_B, FSD_REQ_DISABLE_HB};
  const uint32_t relay_calls = hw.relay_set_calls;
  for (uint32_t i = 0U; i < sizeof(banned); i++) {
    ASSERT_EQ(ctrl(&fw, banned[i], 0U, 1U, resp, sim.now_us), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_ERR_DISABLED_IN_ROUTE1);
    ASSERT_EQ(fw.ctx.host_stats.last_rejected_cmd, banned[i]);
  }
  for (uint16_t bus = 0U; bus < 3U; bus++) {
    ASSERT_EQ(ctrl(&fw, FSD_REQ_CLEAR_QUEUE, bus, 0U, resp, sim.now_us), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  }
  rejected += sizeof(banned) + 3U;
  ASSERT_EQ(fw.ctx.host_stats.rejected_cnt, rejected);
  ASSERT_EQ(hw.relay_set_calls, relay_calls);
  ASSERT_EQ(hw.mirror_clear_calls, 0U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CLEAR_QUEUE, FSD_FW_CLEAR_RX_MIRROR, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(hw.mirror_clear_calls, 1U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_MIRROR_RESET, 0U, 0U, resp, sim.now_us), 0U);
  ASSERT_EQ(hw.mirror_reset_calls, 1U);

  /* Full config remains locked while driving, even outside a coop intervention. */
  const FsdHybridConfig before = fw.ctx.cfg;
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_STAGE, 4U, 0x0101U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_COMMIT, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(hw.dfu_calls, 0U);
  ASSERT_EQ(hw.reset_calls, 0U);
  ASSERT_EQ(memcmp(&fw.ctx.cfg, &before, sizeof(before)), 0);
  ASSERT_EQ(fw.ctx.host_stats.rejected_cnt, rejected + 2U);

  /* Fan control is always allowed and clamped */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_SET_FAN_POWER, 150U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(hw.fan_pct, 100U);

  /* 60 s of total host silence: forwarding, relay and FSM are unaffected */
  const uint32_t tx_488_before = hw.tx_488_cnt;
  const uint32_t release_before = hw.relay_release_calls;
  const uint32_t bootkicks_before = hw.bootkick_calls;
  fw_run(&fw, &sim, &drive, 3000);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(fw.ctx.fault_mask, FSD_FAULT_NONE);
  ASSERT_TRUE(fw.relay_engaged && hw.relay);
  ASSERT_EQ(hw.relay_release_calls, release_before);
  ASSERT_EQ(hw.tx_488_cnt - tx_488_before, 3000U);
  ASSERT_TRUE(fsd_telem_ring_overflow(&fw.ctx.telem_ring) > 0U); /* undrained telemetry just drops */
  ASSERT_EQ(hw.bootkick_calls - bootkicks_before, 60U);
  ASSERT_EQ(hw.bootkick_ping_true, 0U);
  ASSERT_TRUE(hw.bootkick_last_ign);

  /* 0xF3 ping only feeds bootkick */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_HOST_PING, 0U, 0U, resp, sim.now_us), 0U);
  fw_run(&fw, &sim, &drive, 50);
  ASSERT_EQ(hw.bootkick_ping_true, 1U);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(hw.relay);

  /* Parked: DFU / reset allowed, each returning the 1-byte gate result first */
  fw_run(&fw, &sim, &CYC_PARKED, 10);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_ENTER_DFU, 7U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(hw.dfu_calls, 0U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_ENTER_DFU, FSD_FW_DFU_SOFTLOADER, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(hw.dfu_calls, 0U); /* reply first; the next tick re-checks the gate and acts */
  fw_tick(&fw, &sim);
  ASSERT_EQ(hw.dfu_calls, 1U);
  ASSERT_EQ(hw.dfu_mode, FSD_FW_DFU_SOFTLOADER);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_MCU_RESET, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(hw.reset_calls, 0U);
  fw_tick(&fw, &sim);
  ASSERT_EQ(hw.reset_calls, 1U);
  fw_tick(&fw, &sim);
  ASSERT_EQ(hw.reset_calls, 1U); /* one-shot */
}

/* 5. Chunked control protocol round-trips with CRC32 */
static void test_control_protocol_round_trips(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);

  /* Empty rings / unstaged chunk return 0 bytes */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_TELEM_READ, 1U, 0U, resp, 0U), 0U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_TELEM_READ, 0U, 0U, resp, 0U), 0U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_STEER_EVT_READ, 0U, 0U, resp, 0U), 0U);

  fw_arm(&fw, &sim, 20.0f);
  const Cycle drive = {20.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U, FSD_GEAR_D, 0.5f,
                       FSD_STEER_CTRL_FSD, 0U};
  fw_run(&fw, &sim, &drive, 5);

  /* 0xA0: 92 B telemetry in two chunks */
  uint8_t buf[128];
  ASSERT_EQ(ctrl(&fw, FSD_REQ_TELEM_READ, 0U, 0U, resp, sim.now_us), 64U);
  memcpy(buf, resp, 64U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_TELEM_READ, 1U, 0U, resp, sim.now_us), 28U);
  memcpy(&buf[64], resp, 28U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_TELEM_READ, 1U, 0U, resp, sim.now_us), 28U); /* re-read is idempotent */
  FsdTelemetryV1 t;
  memcpy(&t, buf, sizeof(t));
  ASSERT_TRUE(fsd_telem_verify(&t));
  ASSERT_EQ(t.seq, 1U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_TELEM_READ, 0U, 0U, resp, sim.now_us), 64U);
  memcpy(&t, resp, 64U);
  ASSERT_EQ(t.seq, 2U);

  /* 0xA1: 36 B steering event in one transfer */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_STEER_EVT_READ, 0U, 0U, resp, sim.now_us), 36U);
  FsdSteerEventV1 evt;
  memcpy(&evt, resp, sizeof(evt));
  ASSERT_TRUE(fsd_steer_evt_verify(&evt));
  ASSERT_EQ(evt.dest_bus, FSD_BUS_PARTY);
  ASSERT_EQ(evt.modified, 0U);

  /* 0xA2: 64 B status with CRC32 */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_STATUS_READ, 0U, 0U, resp, sim.now_us), 64U);
  FsdFwStatusV1 st;
  memcpy(&st, resp, sizeof(st));
  ASSERT_EQ(st.magic, FSD_FW_STATUS_MAGIC);
  ASSERT_EQ(st.version, FSD_FW_STATUS_VERSION);
  ASSERT_EQ(st.hw_type, FSD_FW_HW_TYPE_DOS);
  ASSERT_EQ(st.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(st.steer_proto, FSD_STEER_PROTO_THREE_BIT);
  ASSERT_EQ(st.harness_status, HARNESS_NORMAL);
  ASSERT_EQ(st.relay_driven, 1U);
  ASSERT_EQ(st.voltage_mv, 13800U);
  ASSERT_EQ(st.uptime_s, fw.uptime_s);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_RELAY_ENGAGED) != 0U);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_COOP_ENABLED) == 0U);
  ASSERT_EQ(st.can_rx_cnt[FSD_BUS_AP_PARTY], fw.can_rx_cnt[FSD_BUS_AP_PARTY]);
  ASSERT_EQ(st.crc32, fsd_crc32(resp, offsetof(FsdFwStatusV1, crc32)));
  ASSERT_EQ(rd_u32(&resp[60]), st.crc32);

  /* 0xA3: config in 64 B chunks */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_READ, 0U, 0U, resp, sim.now_us), 64U);
  memcpy(buf, resp, 64U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_READ, 1U, 0U, resp, sim.now_us), 32U);
  memcpy(&buf[64], resp, 32U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_READ, 2U, 0U, resp, sim.now_us), 0U);
  FsdHybridConfig rd;
  memcpy(&rd, buf, sizeof(rd));
  ASSERT_TRUE(fsd_config_validate(&rd));
  ASSERT_EQ(rd.enabled, 0U);

  /* 0xA4 / 0xA5 while parked: stage 16-bit words, commit validates CRC (M3 build policy) */
  fw_run(&fw, &sim, &CYC_PARKED, 10);
  fw.allow_m3_coop = true;
  FsdHybridConfig next = fsd_config_default_m3();
  next.deadzone_nm = 0.6f;
  fsd_config_seal(&next);
  const uint8_t *src = (const uint8_t *)&next;
  for (uint16_t off = 0U; off < sizeof(next); off += 2U) {
    const uint16_t word = (uint16_t)(src[off] | (src[off + 1U] << 8U));
    ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_STAGE, off, word, resp, sim.now_us), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_OK);
  }
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_STAGE, 3U, 0U, resp, sim.now_us), 1U);   /* odd offset */
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_STAGE, (uint16_t)sizeof(next), 0U, resp, sim.now_us), 1U); /* past end */
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(fw.ctx.cfg.enabled, 0U); /* staging alone changes nothing */
  ASSERT_TRUE(fw.allow_m3_coop);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_COMMIT, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(memcmp(&fw.ctx.cfg, &next, sizeof(next)), 0);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_READ, 0U, 0U, resp, sim.now_us), 64U);
  ASSERT_EQ(memcmp(resp, &next, 64U), 0);

  /* Corrupt staged CRC is rejected and leaves the active config intact */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_STAGE, 4U, 0x0000U, resp, sim.now_us), 1U); /* enabled = 0, stale crc */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_COMMIT, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(memcmp(&fw.ctx.cfg, &next, sizeof(next)), 0);

  /* Small fixed-format requests */
  ASSERT_EQ(ctrl(&fw, FSD_REQ_GET_MICROS, 0U, 0U, resp, 0x12345678U), 4U);
  ASSERT_EQ(rd_u32(resp), 0x12345678U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_GET_FAN_RPM, 0U, 0U, resp, sim.now_us), 2U);
  ASSERT_EQ(resp[0] | (resp[1] << 8U), 4321);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_GET_HW_TYPE, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_FW_HW_TYPE_DOS);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_MIRROR_RESET, 0U, 0U, resp, sim.now_us), 0U);
  ASSERT_EQ(hw.mirror_reset_transport, FSD_FW_TRANSPORT_USB);
  ASSERT_EQ(ctrl_on(&fw, FSD_FW_TRANSPORT_SPI, FSD_REQ_MIRROR_RESET, 0U, 0U, resp, sim.now_us), 0U);
  ASSERT_EQ(hw.mirror_reset_transport, FSD_FW_TRANSPORT_SPI);
  ASSERT_EQ(ctrl_on(&fw, FSD_FW_TRANSPORT_CNT, FSD_REQ_GET_HW_TYPE, 0U, 0U, resp, sim.now_us), 0U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CAN_HEALTH, 2U, 0U, resp, sim.now_us), 64U);
  ASSERT_EQ(resp[0], 0xA2U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CAN_HEALTH, 3U, 0U, resp, sim.now_us), 0U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_GET_UID, 0U, 0U, resp, sim.now_us), 12U);
  ASSERT_EQ(resp[11], 0x1BU);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_GET_VERSION, 0U, 0U, resp, sim.now_us), strlen(FSD_FW_VERSION_STR));
  ASSERT_EQ(memcmp(resp, FSD_FW_VERSION_STR, strlen(FSD_FW_VERSION_STR)), 0);
  ASSERT_EQ(ctrl(&fw, 0x42U, 0U, 0U, resp, sim.now_us), 0U); /* unknown: empty reply */
}


/* 6. Every relay release (ISR fault, tick, enqueue failure) cancels queued + in-mailbox TX */
static void test_tx_abort_on_every_relay_release(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  fw_arm(&fw, &sim, 20.0f);
  (void)fw_cycle(&fw, &sim, &CYC_IDLE_DRIVE);
  ASSERT_TRUE(hw.tx_pending > 0U); /* forwards still queued / occupying mailboxes */
  ASSERT_EQ(hw.abort_calls, 0U);

  /* In-ISR release on EPAS fault */
  sim.now_us += 20000U;
  const FsdCanPacket p370 = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_FAULT, 0U, false, true, sim.cnt_370++ & 0x0FU,
                                       sim.now_us);
  const uint32_t pending = hw.tx_pending;
  fw_rx(&fw, &p370);
  ASSERT_TRUE(!hw.relay);
  ASSERT_EQ(hw.abort_calls, 1U);
  ASSERT_EQ(hw.tx_pending, 0U);
  ASSERT_EQ(hw.aborted_frames, pending);
  fw_tick(&fw, &sim); /* already released: no second abort needed, nothing re-queued */
  ASSERT_EQ(hw.tx_pending, 0U);

  /* Tick-driven release (ignition leaves drive): FSM stops wanting the relay at the tick */
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  memset(&sim, 0, sizeof(sim));
  fw_arm(&fw, &sim, 20.0f);
  ASSERT_TRUE(hw.tx_pending > 0U);
  fsd_fw_tick_10hz(&fw, sim.now_us, FSD_FW_HARNESS_NC, true, true, 13800U); /* harness lost */
  ASSERT_TRUE(!hw.relay);
  ASSERT_TRUE(!fw.relay_engaged);
  ASSERT_EQ(hw.abort_calls, 1U);
  ASSERT_EQ(hw.tx_pending, 0U);

  /* Relay readback failure at the tick also aborts */
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  memset(&sim, 0, sizeof(sim));
  fw_arm(&fw, &sim, 20.0f);
  hw.relay_readback_broken = true;
  sim.now_us += 100000U;
  fw_tick(&fw, &sim);
  ASSERT_TRUE((fw.ctx.fault_mask & FSD_FAULT_RELAY_MALFUNCTION) != 0U);
  ASSERT_EQ(hw.abort_calls, 1U);
  ASSERT_EQ(hw.tx_pending, 0U);
}

/* 7. A forward that cannot be enqueued latches FAULT_BYPASS with no phantom TX state */
static void test_mailbox_failure_latches_bypass(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  fw_arm(&fw, &sim, 20.0f);
  fsd_fw_forward_failed(&fw);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_EQ(fw.ctx.fault_mask, FSD_FAULT_FWD_TX_FAILURE);
  ASSERT_TRUE(!hw.relay && !fw.ctx.last_tx_angle_valid);
  ASSERT_EQ(fw.tx_overflow_cnt, 0U);
  fsd_fw_forward_failed(&fw);
  ASSERT_EQ(hw.abort_calls, 1U);

  /* Recoverable: read-only bypass for the 3 s healthy cooldown, then re-arms without Park */
  fw_run(&fw, &sim, &CYC_IDLE_DRIVE, 150);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE(!hw.relay && fw.ctx.ignition_drive);
  fw_run(&fw, &sim, &CYC_IDLE_DRIVE, 60);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(fw.ctx.fault_mask, FSD_FAULT_NONE);
  ASSERT_TRUE(hw.relay && fw.relay_engaged);
}

static void test_forward_enqueue_failure_latches_bypass(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  const FsdHybridConfig m3 = fsd_config_default_m3();
  fsd_hybrid_init(&fw.ctx, &m3); /* test-only: M3 so the 0x488 is actually modified */
  fw_arm(&fw, &sim, 25.0f);
  const Cycle c = {25.0f, 2.0f, 1.8f, 1U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U, FSD_GEAR_D, 2.0f,
                   FSD_STEER_CTRL_FSD, 0U};
  for (int i = 0; i < 5; i++) {
    (void)fw_cycle(&fw, &sim, &c);
  }
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_COOP_ACTIVE);
  ASSERT_TRUE(fw.ctx.last_tx_angle_valid);

  /* Everything up to the 0x488 forwards fine; the modified 0x488 itself cannot be enqueued */
  sim.now_us += 20000U;
  const FsdCanPacket p488 = make_0x488(c.fsd_angle, c.ctrl, true, 0U, sim.cnt_488++ & 0x0FU, sim.now_us);
  hw.tx_fail = true;
  const uint32_t mirrors_before = hw.mirror_cnt;
  fw_rx(&fw, &p488);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE((fw.ctx.fault_mask & FSD_FAULT_FWD_TX_FAILURE) != 0U);
  ASSERT_TRUE(!hw.relay);
  ASSERT_TRUE(!fw.relay_engaged);
  ASSERT_EQ(hw.abort_calls, 1U);
  ASSERT_EQ(hw.tx_pending, 0U);
  ASSERT_TRUE(!fw.ctx.last_tx_angle_valid);
  ASSERT_EQ(fw.tx_overflow_cnt, 1U);
  /* Only the raw RX frame is mirrored: zero modified-TX receipts for an unsent frame */
  ASSERT_EQ(hw.mirror_cnt - mirrors_before, 1U);
  ASSERT_EQ(hw.mirror_log[(hw.mirror_cnt - 1U) % MIRROR_LOG_CAP].returned, 0U);
  /* Last steering event must explicitly record the enqueue drop (dest_bus == -1, FWD_TX_FAILED) */
  FsdSteerEventV1 last_evt = {0};
  while (fsd_steer_ring_pop(&fw.ctx.steer_ring, &last_evt)) {
  }
  ASSERT_EQ(last_evt.dest_bus, FSD_BUS_DROP);
  ASSERT_EQ(last_evt.modified, 0U);
  ASSERT_EQ(last_evt.guard_reason, FSD_GUARD_FWD_TX_FAILED);

  /* Latched: queue recovery does not re-arm while driving */
  hw.tx_fail = false;
  const uint32_t tx_before = hw.tx_cnt;
  fw_run(&fw, &sim, &CYC_IDLE_DRIVE, 50);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_FAULT_BYPASS);
  ASSERT_TRUE(!hw.relay);
  ASSERT_EQ(hw.tx_cnt, tx_before);

  /* Also verify post-enqueue relay abort distinguishes in-flight abort from completed TX */
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  memset(&sim, 0, sizeof(sim));
  fw_arm(&fw, &sim, 20.0f);
  (void)fw_cycle(&fw, &sim, &CYC_IDLE_DRIVE);
  const uint32_t inflight_before = fw.x488_tx_inflight_cnt;
  ASSERT_TRUE(inflight_before > 0U);
  /* An unrelated PARTY TX (0x2B9) completing ahead of queued 0x488 must NOT clear 0x488 inflight */
  fsd_fw_on_can_tx_done(&fw, FSD_BUS_PARTY, FSD_CAN_ID_DAS_CONTROL, false, false);
  ASSERT_EQ(fw.x488_tx_inflight_cnt, inflight_before);
  /* Exact 0x488 completion decrements by one; full HW+SW bus drain clears all remaining */
  fsd_fw_on_can_tx_done(&fw, FSD_BUS_PARTY, FSD_CAN_ID_DAS_STEERING_CTRL, false, false);
  ASSERT_EQ(fw.x488_tx_inflight_cnt, inflight_before - 1U);
  fsd_fw_on_can_tx_done(&fw, FSD_BUS_PARTY, 0U, false, true);
  ASSERT_EQ(fw.x488_tx_inflight_cnt, 0U);
  ASSERT_EQ(fw.can_tx_done_cnt[FSD_BUS_PARTY], 3U);

  /* Queue another 0x488 without completing TX, then trigger an ISR fault -> FWD_TX_ABORTED */
  (void)fw_cycle(&fw, &sim, &CYC_IDLE_DRIVE);
  ASSERT_EQ(fw.x488_tx_inflight_cnt, 1U);
  /* Unrelated frame completing before fault still leaves 0x488 in-flight */
  fsd_fw_on_can_tx_done(&fw, FSD_BUS_PARTY, FSD_CAN_ID_DAS_CONTROL, false, false);
  ASSERT_EQ(fw.x488_tx_inflight_cnt, 1U);
  while (fsd_steer_ring_pop(&fw.ctx.steer_ring, &last_evt)) {
  }
  sim.now_us += 20000U;
  const FsdCanPacket epas_fault = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_FAULT, 0U, false, true,
                                             sim.cnt_370++ & 0x0FU, sim.now_us);
  fw_rx(&fw, &epas_fault);
  ASSERT_EQ(fw.x488_tx_inflight_cnt, 0U);
  ASSERT_TRUE(!fw.ctx.last_tx_angle_valid);
  ASSERT_TRUE(fsd_steer_ring_pop(&fw.ctx.steer_ring, &last_evt));
  ASSERT_EQ(last_evt.dest_bus, FSD_BUS_DROP);
  ASSERT_EQ(last_evt.guard_reason, FSD_GUARD_FWD_TX_ABORTED);
}

/* 8. Both requests recheck coop intervention at the next tick. */
static void test_deferred_maintenance_recheck(void) {
  const uint8_t requests[] = {FSD_REQ_MCU_RESET, FSD_REQ_ENTER_DFU};
  for (uint32_t i = 0U; i < sizeof(requests); i++) {
    FsdFw fw;
    TestBusSim sim = {0};
    uint8_t resp[FSD_FW_CTRL_MAX_RESP];
    fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
    fw.allow_m3_coop = true;
    ASSERT_EQ(ctrl(&fw, requests[i], 0U, 0U, resp, 0U), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_OK);
    ASSERT_EQ(hw.reset_calls + hw.dfu_calls, 0U);
    fw_tick(&fw, &sim);
    ASSERT_EQ(hw.reset_calls + hw.dfu_calls, 1U);
    fw_arm(&fw, &sim, 25.0f);
    ASSERT_EQ(ctrl(&fw, FSD_REQ_SET_RUNTIME_MODES, 1U, 0xFFU, resp, sim.now_us), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_OK);
    ASSERT_EQ(ctrl(&fw, requests[i], 0U, 0U, resp, sim.now_us), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_OK);
    const uint32_t rejected = fw.ctx.host_stats.rejected_cnt;
    const Cycle steer = {25.0f, 2.0f, 1.8f, 1U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U,
                         FSD_GEAR_D, 2.0f, FSD_STEER_CTRL_FSD, 0U};
    (void)fw_cycle(&fw, &sim, &steer);
    ASSERT_EQ(fw.ctx.state, HYBRID_STATE_COOP_ACTIVE);
    ASSERT_EQ(fw.pending_maint_req, 0U);
    if (i == 1U) {
      ASSERT_EQ(ctrl(&fw, FSD_REQ_SET_RUNTIME_MODES, 0U, 0xFFU, resp, sim.now_us), 1U);
      ASSERT_EQ(resp[0], FSD_HOST_OK);
      ASSERT_EQ(fw.ctx.state, HYBRID_STATE_COOP_RETURNING);
    }
    fw_tick(&fw, &sim);
    ASSERT_EQ(fw.maint_cancel_cnt, 1U);
    ASSERT_EQ(fw.pending_maint_req, 0U);
    ASSERT_EQ(fw.ctx.host_stats.rejected_cnt, rejected + 1U);
    ASSERT_EQ(ctrl(&fw, requests[i], 0U, 0U, resp, sim.now_us), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_ERR_LOCKED_DRIVING);
    /* Independently exercise the final tick check with an already pending request. */
    fw.pending_maint_req = requests[i];
    fw_tick(&fw, &sim);
    ASSERT_EQ(fw.maint_cancel_cnt, 2U);
    ASSERT_EQ(fw.pending_maint_req, 0U);
    fw_run(&fw, &sim, &CYC_PARKED, 40);
    ASSERT_EQ(hw.reset_calls + hw.dfu_calls, 1U);
  }
}

static void test_runtime_mode_request(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  fw.allow_m3_coop = false;
  ASSERT_EQ(FSD_REQ_SET_RUNTIME_MODES, 0xA6U);
  const FsdHybridConfig before = fw.ctx.cfg;
  const uint16_t bad[][2] = {{2U, 0U}, {1U, 3U}, {0x100U, 0U}, {0U, 0x1FFU}};
  for (uint32_t i = 0U; i < sizeof(bad) / sizeof(bad[0]); i++) {
    ASSERT_EQ(ctrl(&fw, 0xA6U, bad[i][0], bad[i][1], resp, 0U), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  }
  for (uint16_t mode = 0U; mode <= 2U; mode++) {
    ASSERT_EQ(ctrl(&fw, 0xA6U, mode == 0U ? 1U : 0U, mode, resp, 0U), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  }
  ASSERT_EQ(fw.ctx.host_stats.rejected_cnt, 3U);
  ASSERT_EQ(ctrl(&fw, 0xA6U, 0U, 0xFFU, resp, 0U), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(memcmp(&before, &fw.ctx.cfg, sizeof(before)), 0);
  fw.allow_m3_coop = true;
  ASSERT_EQ(ctrl(&fw, 0xA6U, 1U, 2U, resp, 0U), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_BOOT_BYPASS);
  ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
  ASSERT_TRUE((fsd_fw_build_status(&fw, 0U).flags & FSD_FW_FLAG_NAG_SL) != 0U);
  fw_arm(&fw, &sim, 20.0f);
  fw.ctx.nag.sl_phase = FSD_SL_WAIT;
  fw.ctx.nag.sl_output_raw = 1980U;
  ASSERT_EQ(ctrl_on(&fw, FSD_FW_TRANSPORT_SPI, 0xA6U, 0xFFU, 1U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.nag.sl_phase, FSD_SL_RELEASE);
  const uint16_t flags = fsd_fw_build_status(&fw, sim.now_us).flags;
  ASSERT_TRUE((flags & FSD_FW_FLAG_NAG_KILL) && (flags & FSD_FW_FLAG_COOP_ENABLED));
  ASSERT_EQ(flags & (FSD_FW_FLAG_NAG_SL | FSD_FW_FLAG_MAINT_UNLOCKED), 0U);
  ASSERT_EQ(memcmp(&fw.cfg_stage, &fw.ctx.cfg, sizeof(before)), 0);
  ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
  ASSERT_EQ(ctrl(&fw, 0xA6U, 0U, 0xFFU, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.cfg.nag_mode, FSD_NAG_MODE_KILL);
  ASSERT_EQ(fw.ctx.cfg.enabled, 0U);
}

static void test_hw4_das_status_cadence(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  Cycle c = CYC_IDLE_DRIVE;
  c.skip = SKIP_39B;
  uint32_t next = 10000U;
  for (int i = 1; i <= 100; i++) {
    if (next <= sim.now_us + 20000U) {
      const FsdCanPacket p = make_0x39b(c.ap, 0U, 0U, 0U, 0U, 80U, sim.cnt_39b++, next);
      fw_rx(&fw, &p);
      next += 510000U;
    }
    (void)fw_cycle(&fw, &sim, &c);
    if ((i % 5) == 0) { fw_tick(&fw, &sim); }
    if (sim.cnt_39b < 3U) { ASSERT_TRUE(!hw.relay); }
  }
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_EQ(hw.relay, !FSD_PASSIVE_LISTEN_ONLY);
  ASSERT_EQ(fw.relay_engaged, hw.relay);
  if (FSD_PASSIVE_LISTEN_ONLY) { ASSERT_EQ(hw.tx_cnt, 0U); }
}

/* 9. Stale OEM-idle evidence (0x39B / 0x488 / 0x286) cannot unlock the gear == P branch */
static void test_stale_oem_idle_evidence_locks_parked_branch(void) {
  const uint8_t skips[3] = {SKIP_39B, SKIP_488, SKIP_286};
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  for (uint32_t k = 0U; k < 3U; k++) {
    FsdFw fw;
    TestBusSim sim = {0};
    fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
    fw_run(&fw, &sim, &CYC_PARKED, 40);
    FsdHostGateContext g = fsd_hybrid_host_gate_ctx(&fw.ctx, sim.now_us);
    ASSERT_TRUE(fsd_host_maintenance_unlocked(&g)); /* fresh: branch 2 (gear P) unlocks */
    ASSERT_TRUE(!(g.lv_power_fresh && !g.ignition_drive)); /* branch 1 is not what unlocks */

    Cycle stale = CYC_PARKED;
    stale.skip = skips[k];
    if (stale.skip == SKIP_39B) {
      fw_run(&fw, &sim, &stale, 60); /* Exactly 1.2 s is still fresh */
      g = fsd_hybrid_host_gate_ctx(&fw.ctx, sim.now_us);
      ASSERT_TRUE(fsd_host_maintenance_unlocked(&g));
      fw_run(&fw, &sim, &stale, 1);
    } else {
      fw_run(&fw, &sim, &stale, 30);
    }
    g = fsd_hybrid_host_gate_ctx(&fw.ctx, sim.now_us);
    ASSERT_TRUE(g.gear_fresh && (g.gear == FSD_GEAR_P) && g.esp_b_fresh && g.standstill);
    ASSERT_TRUE(!fsd_host_maintenance_unlocked(&g));
    ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_COMMIT, 0U, 0U, resp, sim.now_us), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_ERR_LOCKED_DRIVING);
    ASSERT_EQ(fw.pending_maint_req, 0U);
  }
}

/* 10. Relay settle window is latched: no blind window after a full u32 microsecond wrap */
static void test_relay_settle_latch_survives_u32_wrap(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  fw_arm(&fw, &sim, 20.0f);
  fw_run(&fw, &sim, &CYC_IDLE_DRIVE, 10); /* 200 ms split */
  ASSERT_TRUE(fw.relay_settled);
  /* 2^32 us + 1 ms after the split the raw elapsed time reads 1 ms again */
  FsdCanPacket leak = make_0x488(0.0f, 0U, true, 0U, 3U, fw.relay_engaged_ts_us + 1000U);
  leak.bus = FSD_BUS_PARTY;
  ASSERT_TRUE(fsd_elapsed_us(leak.ts_us, fw.relay_engaged_ts_us) < FSD_FW_RELAY_SETTLE_US);
  fw_rx(&fw, &leak);
  ASSERT_TRUE((fw.ctx.fault_mask & FSD_FAULT_RELAY_MALFUNCTION) != 0U);
  ASSERT_TRUE(!hw.relay);
  ASSERT_TRUE(!fw.relay_settled); /* re-armed for the next split */
}

/* 11. No interception until the required CAN controllers are up */
static void test_can_not_ready_blocks_interception(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  fw.can_init_diag = 0x018BU;
  for (int i = 0; i < 40; i++) {
    (void)fw_cycle(&fw, &sim, &CYC_IDLE_DRIVE);
    if ((i % 5) == 4) {
      fsd_fw_tick_10hz(&fw, sim.now_us, HARNESS_NORMAL, false, true, 13800U);
    }
  }
  ASSERT_TRUE(!fw.relay_engaged);
  ASSERT_TRUE(!hw.relay);
  ASSERT_EQ(hw.tx_cnt, 0U);
  ASSERT_EQ(ctrl(&fw, FSD_REQ_STATUS_READ, 0U, 0U, resp, sim.now_us), 64U);
  FsdFwStatusV1 st;
  memcpy(&st, resp, sizeof(st));
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_HARNESS_READY) == 0U);
  ASSERT_EQ(st.can_init_diag, 0x018BU);
  /* CAN comes up: arming proceeds normally */
  fw_arm(&fw, &sim, 20.0f);
}

/* 12. RTR never reaches core/, classic DLC > 8 is dropped, CAN-FD BRS is preserved per frame */
static void test_rtr_dlc_and_brs_handling(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  fw_arm(&fw, &sim, 20.0f);

  /* RTR 0x370 whose (stale) bytes would decode as an EPAS fault: forwarded as RTR, not decoded */
  sim.now_us += 20000U;
  FsdCanPacket f370 = make_0x370(0.0f, 0.0f, 0U, FSD_EAC_FAULT, 0U, false, true, sim.cnt_370 & 0x0FU, sim.now_us);
  CANPacket_t rtr = to_wire(&f370);
  rtr.meta = CAN_META_RTR;
  fsd_fw_on_can_rx(&fw, &rtr, sim.now_us);
  ASSERT_EQ(fw.ctx.fault_mask, FSD_FAULT_NONE);
  ASSERT_TRUE(hw.relay);
  ASSERT_EQ(fw.rx_rtr_cnt, 1U);
  ASSERT_EQ(hw.last_tx_bus, FSD_BUS_AP_PARTY);
  ASSERT_EQ(hw.last_tx.meta, CAN_META_RTR);
  ASSERT_EQ(hw.last_tx.addr, FSD_CAN_ID_EPAS_SYS_STATUS);

  /* Classic frame claiming DLC 12: dropped before core/, not forwarded, not mirrored */
  CANPacket_t bad = to_wire(&f370);
  bad.data_len_code = 9U;
  const uint32_t tx_before = hw.tx_cnt;
  const uint32_t mirrors_before = hw.mirror_cnt;
  fsd_fw_on_can_rx(&fw, &bad, sim.now_us);
  ASSERT_EQ(fw.rx_bad_dlc_cnt, 1U);
  ASSERT_EQ(hw.tx_cnt, tx_before);
  ASSERT_EQ(hw.mirror_cnt, mirrors_before);
  ASSERT_EQ(fw.ctx.fault_mask, FSD_FAULT_NONE);

  /* CAN-FD: BRS travels with each frame, independent of the previous one */
  CANPacket_t fd;
  memset(&fd, 0, sizeof(fd));
  fd.fd = 1U;
  fd.bus = FSD_BUS_PARTY;
  fd.addr = 0x123U;
  fd.data_len_code = can_wire_len_to_dlc(16U);
  fd.meta = CAN_META_BRS;
  can_wire_set_checksum(&fd);
  fsd_fw_on_can_rx(&fw, &fd, sim.now_us);
  ASSERT_EQ(hw.last_tx.meta, CAN_META_BRS);
  ASSERT_EQ(hw.last_tx_bus, FSD_BUS_AP_PARTY);
  fd.meta = 0U;
  fsd_fw_on_can_rx(&fw, &fd, sim.now_us);
  ASSERT_EQ(hw.last_tx.meta, 0U);
  ASSERT_TRUE(can_wire_check_checksum(&hw.last_tx)); /* meta is outside the wire checksum */
}

/* 13. M2a build policy: 0xA5 rejects any enabled config even when parked */
static void test_m2a_passthrough_lock(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  if (!FSD_DEFAULT_COOP_ENABLED) {
    ASSERT_EQ(FSD_ALLOW_M3_COOP, 0);
  }
  ASSERT_TRUE(!fw.allow_m3_coop);
  fw_run(&fw, &sim, &CYC_PARKED, 40);

  FsdHybridConfig next = fsd_config_default_m3();
  fsd_config_seal(&next);
  ASSERT_TRUE(next.enabled != 0U);
  const uint8_t *src = (const uint8_t *)&next;
  for (uint16_t off = 0U; off < sizeof(next); off += 2U) {
    const uint16_t word = (uint16_t)(src[off] | (src[off + 1U] << 8U));
    ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_STAGE, off, word, resp, sim.now_us), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_OK);
  }
  const uint32_t rejected = fw.ctx.host_stats.rejected_cnt;
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_COMMIT, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(fw.ctx.host_stats.rejected_cnt, rejected + 1U);
  ASSERT_EQ(fw.ctx.cfg.enabled, 0U);
  ASSERT_EQ(fw.cfg_stage.enabled, 0U); /* staging restarts from the active pass-through config */

  /* A pass-through (enabled = 0) config is still accepted */
  FsdHybridConfig pt = fsd_config_default_passthrough();
  pt.deadzone_nm = 0.7f;
  fsd_config_seal(&pt);
  src = (const uint8_t *)&pt;
  for (uint16_t off = 0U; off < sizeof(pt); off += 2U) {
    const uint16_t word = (uint16_t)(src[off] | (src[off + 1U] << 8U));
    ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_STAGE, off, word, resp, sim.now_us), 1U);
  }
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_COMMIT, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(memcmp(&fw.ctx.cfg, &pt, sizeof(pt)), 0);

  /* M3 build policy: the same parked upload arms cooperative steering */
  fw.allow_m3_coop = true;
  src = (const uint8_t *)&next;
  for (uint16_t off = 0U; off < sizeof(next); off += 2U) {
    const uint16_t word = (uint16_t)(src[off] | (src[off + 1U] << 8U));
    ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_STAGE, off, word, resp, sim.now_us), 1U);
  }
  ASSERT_EQ(ctrl(&fw, FSD_REQ_CONFIG_COMMIT, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.cfg.enabled, next.enabled);
  Cycle ramp = CYC_IDLE_DRIVE; /* drive away smoothly (a 0 -> 25 m/s step is a speed mismatch) */
  for (int v = 1; v <= 25; v++) {
    ramp.v = (float)v;
    fw_run(&fw, &sim, &ramp, 5);
  }
  fw_arm(&fw, &sim, 25.0f);
  const Cycle c = {25.0f, 2.0f, 1.8f, 1U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U, FSD_GEAR_D, 2.0f,
                   FSD_STEER_CTRL_FSD, 0U};
  fw_run(&fw, &sim, &c, 10);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_COOP_ACTIVE);
}

static uint8_t stage_commit(FsdFw *fw, const FsdHybridConfig *cfg, uint32_t now_us) {
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  const uint8_t *src = (const uint8_t *)cfg;
  for (uint16_t off = 0U; off < sizeof(*cfg); off += 2U) {
    const uint16_t word = (uint16_t)(src[off] | (src[off + 1U] << 8U));
    ASSERT_EQ(ctrl(fw, FSD_REQ_CONFIG_STAGE, off, word, resp, now_us), 1U);
    if (resp[0] != FSD_HOST_OK) {
      return resp[0];
    }
  }
  ASSERT_EQ(ctrl(fw, FSD_REQ_CONFIG_COMMIT, 0U, 0U, resp, now_us), 1U);
  return resp[0];
}

/* 14b. Config v2 nag_mode: M2a rejects nag_mode != 0 even when parked; M3 accepts + flags bits 8/9 */
static void test_nag_mode_config_v2(void) {
  FsdFw fw;
  TestBusSim sim = {0};

  ASSERT_EQ(sizeof(FsdHybridConfig), 96U);
  ASSERT_EQ(FSD_CONFIG_VERSION, 2U);

  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  ASSERT_TRUE(!fw.allow_m3_coop);
  fw_run(&fw, &sim, &CYC_PARKED, 40);

  /* M2a: a pass-through config carrying nag_mode != 0 is rejected (strict pass-through) */
  FsdHybridConfig nag_only = fsd_config_default_passthrough();
  nag_only.nag_mode = FSD_NAG_MODE_KILL;
  fsd_config_seal(&nag_only);
  ASSERT_EQ(nag_only.enabled, 0U);
  const uint32_t rejected = fw.ctx.host_stats.rejected_cnt;
  ASSERT_EQ(stage_commit(&fw, &nag_only, sim.now_us), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(fw.ctx.host_stats.rejected_cnt, rejected + 1U);
  ASSERT_EQ(fw.ctx.cfg.nag_mode, FSD_NAG_MODE_OFF);

  /* M3: nag modes commit and surface as status flags bits 8 (KILL) / 9 (SL), mutually exclusive */
  fw.allow_m3_coop = true;
  FsdHybridConfig kill = fsd_config_default_m3();
  kill.nag_mode = FSD_NAG_MODE_KILL;
  fsd_config_seal(&kill);
  ASSERT_EQ(stage_commit(&fw, &kill, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.cfg.nag_mode, FSD_NAG_MODE_KILL);
  FsdFwStatusV1 st = fsd_fw_build_status(&fw, sim.now_us);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_NAG_KILL) != 0U);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_NAG_SL) == 0U);

  FsdHybridConfig sl = fsd_config_default_m3();
  sl.nag_mode = FSD_NAG_MODE_SL;
  fsd_config_seal(&sl);
  ASSERT_EQ(stage_commit(&fw, &sl, sim.now_us), FSD_HOST_OK);
  st = fsd_fw_build_status(&fw, sim.now_us);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_NAG_SL) != 0U);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_NAG_KILL) == 0U);

  /* Out-of-range nag_mode fails validation on commit */
  FsdHybridConfig bad = fsd_config_default_m3();
  bad.nag_mode = 7U;
  fsd_config_seal(&bad);
  ASSERT_TRUE(!fsd_config_validate(&bad));
  ASSERT_EQ(stage_commit(&fw, &bad, sim.now_us), FSD_HOST_ERR_UNKNOWN_CMD);
  ASSERT_EQ(fw.ctx.cfg.nag_mode, FSD_NAG_MODE_SL); /* unchanged */
}

/* 15. M3 hybrid boot (FSD_DEFAULT_COOP_ENABLED) + parked runtime toggle 1 -> 0 -> 1; locked while driving */
static void test_m3_default_boot_parked_toggle(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  memset(&hw, 0, sizeof(hw));
  fsd_fw_init(&fw, &mock_hal, FSD_FW_HW_TYPE_DOS); /* the real boot path, no test override */
  ASSERT_EQ(fw.allow_m3_coop, FSD_ALLOW_M3_COOP != 0);
  ASSERT_EQ(fw.ctx.cfg.enabled, (FSD_DEFAULT_COOP_ENABLED != 0) ? 1U : 0U);
  ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
  ASSERT_EQ(fw.ctx.fault_mask, FSD_FAULT_NONE);
  ASSERT_EQ(memcmp(&fw.cfg_stage, &fw.ctx.cfg, sizeof(fw.ctx.cfg)), 0);
#ifdef FSD_BLACK_PANDA
  ASSERT_EQ(strncmp(FSD_FW_VERSION_STR, "fsd-hybrid-black-", sizeof("fsd-hybrid-black-") - 1U), 0);
#else
  if (FSD_PASSIVE_LISTEN_ONLY) {
    ASSERT_EQ(strcmp(FSD_FW_VERSION_STR, "fsd-hybrid-m2a-listen"), 0);
  } else if (FSD_ALLOW_M3_COOP) {
    ASSERT_EQ(strcmp(FSD_FW_VERSION_STR, "fsd-hybrid-m3.3.4"), 0);
  } else {
    ASSERT_EQ(strcmp(FSD_FW_VERSION_STR, "fsd-hybrid-m2a"), 0);
  }
#endif
  if (!FSD_DEFAULT_COOP_ENABLED) { /* M2a build: emulate the M3 boot so the toggle path is still covered */
    const FsdHybridConfig m3 = fsd_config_default_m3();
    fsd_hybrid_init(&fw.ctx, &m3);
    fw.cfg_stage = fw.ctx.cfg;
    fw.allow_m3_coop = true;
  }

  fw_run(&fw, &sim, &CYC_PARKED, 40);
  FsdFwStatusV1 st = fsd_fw_build_status(&fw, sim.now_us);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_COOP_ENABLED) != 0U);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_MAINT_UNLOCKED) != 0U);

  FsdHybridConfig off = fw.ctx.cfg;
  off.enabled = 0U;
  fsd_config_seal(&off);
  ASSERT_EQ(stage_commit(&fw, &off, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.cfg.enabled, 0U);
  st = fsd_fw_build_status(&fw, sim.now_us);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_COOP_ENABLED) == 0U);

  FsdHybridConfig on = fw.ctx.cfg;
  on.enabled = 1U;
  fsd_config_seal(&on);
  ASSERT_EQ(stage_commit(&fw, &on, sim.now_us), FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.cfg.enabled, 1U);
  st = fsd_fw_build_status(&fw, sim.now_us);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_COOP_ENABLED) != 0U);

  /* Driving: the very first 0xA4 is refused and the active config is untouched */
  Cycle ramp = CYC_IDLE_DRIVE;
  for (int v = 1; v <= 20; v++) {
    ramp.v = (float)v;
    fw_run(&fw, &sim, &ramp, 5);
  }
  st = fsd_fw_build_status(&fw, sim.now_us);
  ASSERT_TRUE((st.flags & FSD_FW_FLAG_MAINT_UNLOCKED) == 0U);
  const uint32_t rejected = fw.ctx.host_stats.rejected_cnt;
  ASSERT_EQ(stage_commit(&fw, &off, sim.now_us), FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(fw.ctx.host_stats.rejected_cnt, rejected + 1U);
  ASSERT_EQ(fw.ctx.cfg.enabled, 1U);
}

/* 14. USB and SPI keep independent telemetry chunk staging */
static void test_per_transport_telemetry_staging(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  fw_reset(&fw, FSD_FW_HW_TYPE_TRES);
  fw_arm(&fw, &sim, 20.0f);
  const Cycle drive = {20.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U, FSD_GEAR_D, 0.5f,
                       FSD_STEER_CTRL_FSD, 0U};
  fw_run(&fw, &sim, &drive, 5);

  uint8_t usb[128];
  uint8_t spi[128];
  ASSERT_EQ(ctrl_on(&fw, FSD_FW_TRANSPORT_USB, FSD_REQ_TELEM_READ, 0U, 0U, resp, sim.now_us), 64U);
  memcpy(usb, resp, 64U);
  ASSERT_EQ(ctrl_on(&fw, FSD_FW_TRANSPORT_SPI, FSD_REQ_TELEM_READ, 0U, 0U, resp, sim.now_us), 64U);
  memcpy(spi, resp, 64U);
  ASSERT_EQ(ctrl_on(&fw, FSD_FW_TRANSPORT_USB, FSD_REQ_TELEM_READ, 1U, 0U, resp, sim.now_us), 28U);
  memcpy(&usb[64], resp, 28U);
  ASSERT_EQ(ctrl_on(&fw, FSD_FW_TRANSPORT_SPI, FSD_REQ_TELEM_READ, 1U, 0U, resp, sim.now_us), 28U);
  memcpy(&spi[64], resp, 28U);
  FsdTelemetryV1 tu;
  FsdTelemetryV1 ts;
  memcpy(&tu, usb, sizeof(tu));
  memcpy(&ts, spi, sizeof(ts));
  ASSERT_TRUE(fsd_telem_verify(&tu)); /* interleaved reads never splice records */
  ASSERT_TRUE(fsd_telem_verify(&ts));
  ASSERT_EQ(tu.seq + 1U, ts.seq);
}

/* 0xA7 arm policy: test option to open the relay while OEM AP/FSD is active (RAM only, any state) */
static void test_arm_policy_request(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[FSD_FW_CTRL_MAX_RESP];
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  fw.allow_m3_coop = false;
  ASSERT_EQ(FSD_REQ_SET_ARM_POLICY, 0xA7U);
  ASSERT_EQ(FSD_FW_FLAG_ARM_WHILE_AP, 1U << 10);
  const FsdHybridConfig before = fw.ctx.cfg;
  const uint16_t bad[][2] = {{2U, 0U}, {0x100U, 0U}, {0U, 1U}, {0U, 0x100U}, {1U, 0x1FFU}};
  for (uint32_t i = 0U; i < sizeof(bad) / sizeof(bad[0]); i++) {
    ASSERT_EQ(ctrl(&fw, 0xA7U, bad[i][0], bad[i][1], resp, 0U), 1U);
    ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  }
  /* M2a: enabling is a counted permanent rejection; 0 and 0xFF are harmless */
  ASSERT_EQ(ctrl(&fw, 0xA7U, 1U, 0U, resp, 0U), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(fw.ctx.host_stats.rejected_cnt, 1U);
  ASSERT_EQ(ctrl(&fw, 0xA7U, 0U, 0xFFU, resp, 0U), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(ctrl(&fw, 0xA7U, 0xFFU, 0U, resp, 0U), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(memcmp(&before, &fw.ctx.cfg, sizeof(before)), 0);
  ASSERT_EQ(fsd_fw_build_status(&fw, 0U).flags & FSD_FW_FLAG_ARM_WHILE_AP, 0U);
  /* M2a also refuses the option through a parked 0xA5 commit */
  fw_run(&fw, &sim, &CYC_PARKED, 40);
  FsdHybridConfig arm_cfg = fsd_config_default_passthrough();
  arm_cfg.arm_while_ap_active = 1U;
  fsd_config_seal(&arm_cfg);
  ASSERT_TRUE(fsd_config_validate(&arm_cfg));
  ASSERT_EQ(stage_commit(&fw, &arm_cfg, sim.now_us), FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  ASSERT_EQ(fw.ctx.cfg.arm_while_ap_active, 0U);

  /* M3 (fresh drive): default waits for OEM idle while FSD is active */
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  memset(&sim, 0, sizeof(sim));
  fw.allow_m3_coop = true;
  const Cycle fsd_on = {20.0f, 0.0f, 0.0f, 0U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U, FSD_GEAR_D, 1.0f,
                        FSD_STEER_CTRL_FSD, 0U};
  fw_run(&fw, &sim, &fsd_on, 100);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_TRUE(!hw.relay);
  /* Enabled while driving: the relay opens with FSD still active, status bit 10 set */
  ASSERT_EQ(ctrl_on(&fw, FSD_FW_TRANSPORT_SPI, 0xA7U, 1U, 0xFFU, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.cfg.arm_while_ap_active, 1U);
  ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
  ASSERT_EQ(memcmp(&fw.cfg_stage, &fw.ctx.cfg, sizeof(before)), 0);
  ASSERT_TRUE((fsd_fw_build_status(&fw, sim.now_us).flags & FSD_FW_FLAG_ARM_WHILE_AP) != 0U);
  fw_run(&fw, &sim, &fsd_on, 40);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
  ASSERT_TRUE(hw.relay && fw.relay_engaged);
  /* 0xFF leaves it unchanged; 0 clears it without dropping the armed relay */
  ASSERT_EQ(ctrl(&fw, 0xA7U, 0xFFU, 0xFFU, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(fw.ctx.cfg.arm_while_ap_active, 1U);
  ASSERT_EQ(ctrl(&fw, 0xA7U, 0U, 0U, resp, sim.now_us), 1U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_EQ(fsd_fw_build_status(&fw, sim.now_us).flags & FSD_FW_FLAG_ARM_WHILE_AP, 0U);
  ASSERT_TRUE(fsd_config_validate(&fw.ctx.cfg));
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
}

static void fw_cruise_speed(FsdFw *fw, const TestBusSim *sim, uint8_t speed) {
  // fw_cycle advances the DI counter even when SKIP_286 suppresses the frame.
  FsdCanPacket di = make_0x286(2U, 0U, (sim->cnt_286 - 1U) & 15U, sim->now_us);
  di.data[2] = speed;
  di.data[3] = 1U;
  di.data[0] = fsd_tesla_compute_checksum(&di);
  fw_rx(fw, &di);
}

static void test_vehicle_assist(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[64];
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  ASSERT_EQ(ctrl(&fw, 0xA9U, 0U, 0U, resp, 0U), 30U);
  ASSERT_EQ(resp[0], 0U);
  ASSERT_EQ(resp[6], 127U);
  ctrl(&fw, 0xAAU, 0U, 0U, resp, 0U);
  ctrl(&fw, 0xABU, 3U, 0U, resp, 0U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_DISABLED_IN_ROUTE1);
  fw.allow_m3_coop = true;
  fw.can_ready = true;
  ctrl(&fw, 0xAAU, 0U, 0U, resp, 0U);
  ctrl(&fw, 0xAAU, 30U, 4U, resp, 0U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  ctrl(&fw, 0xABU, 3U, 0U, resp, 0U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  ctrl(&fw, 0xAAU, 0U, 0U, resp, 0U);
  ctrl(&fw, 0xAAU, 30U, 5U, resp, 0U);
  ctrl(&fw, 0xAAU, 50U, (uint16_t)-5, resp, 0U);
  const uint8_t style[] = {85U, 15U, 0x11U, 0x55U, 0xFFU};
  for (uint16_t i = 0; i < sizeof(style); ++i) {
    ctrl(&fw, 0xAAU, 0x100U + i, style[i], resp, 0U);
    ASSERT_EQ(resp[0], FSD_HOST_OK);
  }
  ctrl_on(&fw, FSD_FW_TRANSPORT_SPI, 0xABU, 3U, 0U, resp, 0U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  ctrl(&fw, 0xABU, 3U, 0U, resp, 0U);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ctrl(&fw, 0xA9U, 0U, 0U, resp, 0U);
  ASSERT_EQ(resp[0], 3U);
  ASSERT_EQ(resp[6], 5U);
  ASSERT_EQ(resp[10], 251U);
  ASSERT_EQ(ctrl(&fw, 0xA9U, 1U, 0U, resp, 0U), 35U);
  ASSERT_EQ(memcmp(resp+30, style, 5), 0);
  ctrl(&fw, 0xAAU, 0U, 0U, resp, 0U);
  ctrl(&fw, 0xAAU, 0x100U, 99U, resp, 0U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  ctrl(&fw, 0xABU, 3U, 0U, resp, 0U);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_UNKNOWN_CMD);
  fw_tick(&fw, &sim);
  ASSERT_TRUE(!fw.vehicle_active);
  FsdCanPacket lamp = {.bus=1U, .addr=0x679U, .len=7U, .ts_us=sim.now_us};
  fw_rx(&fw, &lamp);
  fw_arm(&fw, &sim, 10.0f);
  lamp.ts_us = sim.now_us;
  ASSERT_TRUE(fw.vehicle_active);
  fw_rx(&fw, &lamp);
  FsdCanPacket das = make_0x39b(FSD_AP_AVAILABLE, 0U, 0U, 1U, 0U, 50U, sim.cnt_39b++ & 15U, sim.now_us);
  fw_rx(&fw, &das);
  ASSERT_EQ(fsd_fw_speed_target(&fw), 45U);
  fw_tick(&fw, &sim);
  ASSERT_EQ(hw.last_tx_bus, 1U);
  ASSERT_EQ(hw.last_tx.addr, 0x679U);
  ASSERT_EQ(memcmp(hw.last_tx.data + 1, style + 2, 3), 0);
  ASSERT_EQ(hw.last_tx.data[4] & 127U, 15U);
  ASSERT_TRUE(can_wire_check_checksum(&hw.last_tx));
  ASSERT_EQ(fw.ctx.cfg.enabled, 0U);
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_PASSTHROUGH);
  Cycle c = CYC_IDLE_DRIVE;
  c.skip = SKIP_286 | SKIP_39B;
  c.v = 10.0f;
  FsdCanPacket wheel = {.bus=1U, .addr=0x3C2U, .len=8U, .data={0x29U,0x55U,0,0,0,0,0,0x80U}};
  for (int i = 0; i <= 26; i++) {
    (void)fw_cycle(&fw, &sim, &c);
    fw_cruise_speed(&fw, &sim, 30U);
    das = make_0x39b(FSD_AP_ACTIVE_FSD, 0U, 0U, 1U, 0U, 30U, sim.cnt_39b++ & 15U, sim.now_us);
    fw_rx(&fw, &das);
    wheel.ts_us = sim.now_us;
    hw.vehicle_tx_busy = i == 25;
    fw_rx(&fw, &wheel);
    if (i <= 25) { ASSERT_TRUE(hw.last_tx.addr != 0x3C2U); }
    if (i == 25) {
      ASSERT_TRUE(!fw.wheel.blocked && !fw.wheel.pending);
      const uint32_t sent = hw.tx_cnt;
      fw_tick(&fw, &sim);
      ASSERT_EQ(hw.tx_cnt, sent);
    }
  }
  ASSERT_EQ(fsd_fw_speed_target(&fw), 35U);
  ASSERT_EQ(hw.last_tx_bus, 1U);
  ASSERT_EQ(hw.last_tx.addr, 0x3C2U);
  ASSERT_EQ(hw.last_tx.data[1], 0x55U);
  ASSERT_EQ(hw.last_tx.data[3], 5U);
  ASSERT_TRUE(can_wire_check_checksum(&hw.last_tx));
  ctrl(&fw, 0xAAU, 0U, 0U, resp, sim.now_us);
  ctrl(&fw, 0xABU, 3U, 0U, resp, sim.now_us);
  ASSERT_EQ(resp[0], FSD_HOST_ERR_LOCKED_DRIVING);
  ASSERT_EQ(fsd_fw_speed_target(&fw), 35U);
  ctrl(&fw, 0xAAU, 0U, 0U, resp, sim.now_us);
  ctrl(&fw, 0xAAU, 30U, 5U, resp, sim.now_us);
  ctrl(&fw, 0xAAU, 50U, (uint16_t)-5, resp, sim.now_us);
  ctrl(&fw, 0xABU, 0U, 0U, resp, sim.now_us);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  ASSERT_TRUE(!fw.assist_flags && fw.relay_engaged);
  fsd_fw_drop_relay(&fw);
  ASSERT_TRUE(!fw.vehicle_active);
}

#ifdef FSD_BLACK_PANDA
static void test_speed_without_relay(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  fw_reset(&fw, FSD_FW_HW_TYPE_BLACK);
  hw.allow_vehicle_without_relay = true;
  fw.allow_m3_coop = true;
  fw.assist_flags = 2U;
  fw.offsets[80 / 5 - 1] = 15;
  const Cycle drive = {22.0f, 0.0f, 0.0f, 1U, FSD_EAC_ACTIVE, FSD_AP_ACTIVE_FSD, 2U, 4U,
                       FSD_GEAR_D, 0.0f, FSD_STEER_CTRL_FSD, SKIP_286};
  FsdCanPacket wheel = {.bus=1U, .addr=0x3C2U, .len=8U, .data={0x29U,0x55U,0,0,0,0,0,0x80U}};
  for (int i = 0; i < 200; ++i) {
    fw_cycle(&fw, &sim, &drive);
    fw_cruise_speed(&fw, &sim, (uint8_t)(80U + 5U * hw.tx_cnt));
    wheel.ts_us = sim.now_us;
    fw_rx(&fw, &wheel);
    if (i % 5 == 4) { fw_tick(&fw, &sim); }
    ASSERT_TRUE(!hw.relay && !fw.ctx.cfg.enabled);
    if (hw.tx_cnt) {
      ASSERT_EQ(hw.last_tx_bus, FSD_BUS_VEHICLE);
      ASSERT_EQ(hw.last_tx.addr, 0x3C2U);
      ASSERT_EQ(hw.last_tx.data[3], 5U);
    }
    if (hw.tx_cnt == 2U && fw.assist_flags && !fw.wheel.pending) {
      FsdCanPacket touch = {.bus=1U, .addr=0x3DFU, .len=8U, .ts_us=sim.now_us};
      touch.data[3] = 4U;
      fw_rx(&fw, &touch);
      touch.data[3] = 0U;
      fw_rx(&fw, &touch);
      ASSERT_EQ(fw.assist_flags, 0U);
      ASSERT_TRUE(i < 150);
    }
  }
  ASSERT_EQ(fw.ctx.state, HYBRID_STATE_ARMING_WAIT);
  ASSERT_EQ(fw.assist_flags, 0U);
  ASSERT_EQ(hw.tx_cnt, 2U);
}
#endif

static void test_late_assist_sync(void) {
  FsdFw fw;
  TestBusSim sim = {0};
  uint8_t resp[64];
  fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
  fw.allow_m3_coop = true;
  fw_tick(&fw, &sim);
  FsdCanPacket lamp = {.bus=1U, .addr=0x679U, .len=7U};
  fw_rx(&fw, &lamp);
  fw_arm(&fw, &sim, 0.0f);
  fw_run(&fw, &sim, &CYC_PARKED, 610);
  ASSERT_TRUE(fw.relay_engaged && !fw.vehicle_active);
  ctrl(&fw, 0xAAU, 0U, 0U, resp, sim.now_us);
  ctrl(&fw, 0xAAU, 30U, 20U, resp, sim.now_us);
  ctrl(&fw, 0xABU, 3U, 0U, resp, sim.now_us);
  ASSERT_EQ(resp[0], FSD_HOST_OK);
  fw_tick(&fw, &sim);
  ASSERT_TRUE(!fw.vehicle_active);
  lamp.ts_us = sim.now_us;
  fw_rx(&fw, &lamp);
  fw_run(&fw, &sim, &CYC_PARKED, 20);
  ASSERT_TRUE(fw.vehicle_active && !fw.vehicle_failed);
  ASSERT_TRUE(fw.relay_engaged && hw.relay_release_calls == 0U);
  lamp.ts_us = sim.now_us;
  fw_rx(&fw, &lamp);
  FsdCanPacket das = make_0x39b(FSD_AP_AVAILABLE, 0U, 0U, 0U, 1U, 30U, sim.cnt_39b++ & 15U, sim.now_us);
  fw_rx(&fw, &das);
  fw_tick(&fw, &sim);
  ASSERT_EQ(fsd_fw_speed_target(&fw), 50U);
  ASSERT_EQ(hw.last_tx_bus, 1U);
  ASSERT_EQ(hw.last_tx.addr, 0x679U);
}

static void test_vehicle_isolation(void) {
  for (int failure = 0; failure < 5; failure++) {
    FsdFw fw;
    TestBusSim sim = {0};
    fw_reset(&fw, FSD_FW_HW_TYPE_DOS);
    fw.assist_flags = 3U;
    fw_tick(&fw, &sim);
    FsdCanPacket lamp = {.bus=1U, .addr=0x679U, .len=7U};
    fw_rx(&fw, &lamp);
    vehicle_fail = failure == 0;
    vehicle_stuck = failure == 4;
    fw_arm(&fw, &sim, 20.0f);
    ASSERT_EQ(fw.vehicle_active, !vehicle_fail && !vehicle_stuck);
    if (failure == 1) {
      hw.tx_fail = true;
      fsd_fw_vehicle_tx(&fw, &lamp);
      hw.tx_fail = false;
    } else if (failure == 2) {
      fw.vehicle_failed = true;  // bus-off IRQ
    } else if (failure == 3) {
      vehicle_fail = true;
      uint8_t resp[64];
      fw.allow_m3_coop = true;
      ctrl(&fw, 0xAAU, 0U, 0U, resp, sim.now_us);
      ctrl(&fw, 0xABU, 0U, 0U, resp, sim.now_us);
      ASSERT_EQ(resp[0], FSD_HOST_OK);
    }
    const uint32_t before0 = fw.can_fwd_cnt[0], before2 = fw.can_fwd_cnt[2];
    fw_run(&fw, &sim, &CYC_IDLE_DRIVE, 30);
    ASSERT_TRUE(fw.can_fwd_cnt[0] > before0 && fw.can_fwd_cnt[2] > before2);
    ASSERT_TRUE(fw.relay_engaged && hw.relay && fw.can_ready && !fw.ctx.fault_mask);
    ASSERT_EQ(fw.tx_overflow_cnt, 0U);
    if (failure != 1) { ASSERT_TRUE(fw.vehicle_failed); }
  }
  vehicle_fail = false;
  vehicle_stuck = false;
}

int main(void) {
#ifdef FSD_BLACK_PANDA
  test_speed_without_relay();
#endif
  test_late_assist_sync();
  test_vehicle_isolation();
  test_vehicle_assist();
  test_hw4_das_status_cadence();
  test_can_wire_layout();
  test_default_m2_passthrough_bit_exact();
  test_m3_modify_on_forward_in_rx_hook();
  test_isr_relay_release_and_relay_malfunction();
  test_845_isolation();
  test_control_protocol_round_trips();
  test_tx_abort_on_every_relay_release();
  test_mailbox_failure_latches_bypass();
  test_forward_enqueue_failure_latches_bypass();
  test_deferred_maintenance_recheck();
  test_runtime_mode_request();
  test_arm_policy_request();
  test_stale_oem_idle_evidence_locks_parked_branch();
  test_relay_settle_latch_survives_u32_wrap();
  test_can_not_ready_blocks_interception();
  test_rtr_dlc_and_brs_handling();
  test_m2a_passthrough_lock();
  test_nag_mode_config_v2();
  test_per_transport_telemetry_staging();
  test_m3_default_boot_parked_toggle();
  printf("test_firmware_bridge: OK\n");
  return 0;
}
