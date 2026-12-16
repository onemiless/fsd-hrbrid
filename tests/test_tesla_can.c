#include "tests/test_helpers.h"

static void test_steering_protocols_and_inplace_encode(void) {
  /* HW4 3-bit FSD (ctrl_type=4), left-positive +12.5 deg, haptic=1, counter=9 */
  FsdCanPacket p3 = make_0x488(12.5f, FSD_STEER_CTRL_FSD, true, 1U, 9U, 1000U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&p3));
  ASSERT_EQ(fsd_tesla_get_counter(&p3), 9U);

  FsdSteeringControlMsg sc = {0};
  ASSERT_TRUE(fsd_decode_steering_control(&p3, FSD_STEER_PROTO_THREE_BIT, &sc));
  ASSERT_NEAR(sc.angle_deg, 12.5f, 0.05f);
  ASSERT_EQ(sc.angle_can_01deg, -125); /* right-positive CAN sign */
  ASSERT_EQ(sc.raw_ctrl_type, 4U);
  ASSERT_EQ(sc.logical_ctrl_type, FSD_STEER_CTRL_FSD);
  ASSERT_EQ(sc.haptic, 1U);
  ASSERT_EQ(sc.counter, 9U);
  ASSERT_TRUE(fsd_is_steer_ctrl_coop_eligible(sc.logical_ctrl_type));

  /* In-place update must preserve haptic, 3-bit ctrl_type, and counter verbatim */
  const uint8_t orig_byte2 = p3.data[2];
  ASSERT_TRUE(fsd_encode_steering_angle_inplace(&p3, -7.3f));
  ASSERT_TRUE(fsd_tesla_verify_checksum(&p3));
  ASSERT_EQ(p3.data[2], orig_byte2);
  ASSERT_EQ((p3.data[0] >> 7U) & 1U, 1U);
  ASSERT_TRUE(fsd_decode_steering_control(&p3, FSD_STEER_PROTO_THREE_BIT, &sc));
  ASSERT_NEAR(sc.angle_deg, -7.3f, 0.05f);
  ASSERT_EQ(sc.angle_can_01deg, 73);

  /* Emergency lane keep (3) must never be coop-eligible */
  ASSERT_TRUE(!fsd_is_steer_ctrl_coop_eligible(FSD_STEER_CTRL_EMERGENCY_LANE_KEEP));
  ASSERT_TRUE(!fsd_is_steer_ctrl_coop_eligible(FSD_STEER_CTRL_NONE));

  /* FSD14 2-bit swaps 1 <-> 2 */
  FsdCanPacket p2 = make_0x488(-5.0f, 1U, false, 0U, 3U, 2000U);
  ASSERT_TRUE(fsd_decode_steering_control(&p2, FSD_STEER_PROTO_FSD14_2BIT, &sc));
  ASSERT_EQ(sc.logical_ctrl_type, FSD_STEER_CTRL_LANE_KEEP_ASSIST);
  ASSERT_TRUE(fsd_decode_steering_control(&p2, FSD_STEER_PROTO_LEGACY_2BIT, &sc));
  ASSERT_EQ(sc.logical_ctrl_type, FSD_STEER_CTRL_ANGLE_CONTROL);
}

static void test_epas_and_longitudinal_decoders(void) {
  FsdCanPacket epas_pkt = make_0x370(18.4f, 1.35f, 2U, FSD_EAC_ACTIVE, 0U, false, true, 11U, 1000U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&epas_pkt));
  FsdEpasStatusMsg epas = {0};
  ASSERT_TRUE(fsd_decode_epas_status(&epas_pkt, &epas));
  ASSERT_NEAR(epas.sas_deg, 18.4f, 0.05f);
  ASSERT_NEAR(epas.torque_nm, 1.35f, 0.01f);
  ASSERT_EQ(epas.sas_can_01deg, -184);
  ASSERT_EQ(epas.torque_can_cnm, -135);
  ASSERT_EQ(epas.hands_on_level, 2U);
  ASSERT_EQ(epas.eac_status, FSD_EAC_ACTIVE);
  ASSERT_TRUE(epas.sas_qf_valid);
  ASSERT_TRUE(!epas.steering_fault);

  FsdCanPacket das_ctrl_pkt = make_0x2b9(110.5f, 4U, 1U, -2.4f, 1.2f, 5U, 1000U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&das_ctrl_pkt));
  ASSERT_EQ(fsd_tesla_get_counter(&das_ctrl_pkt), 5U);
  FsdDasControlMsg dc = {0};
  ASSERT_TRUE(fsd_decode_das_control(&das_ctrl_pkt, &dc));
  ASSERT_NEAR(dc.set_speed_kph, 110.5f, 0.1f);
  ASSERT_EQ(dc.acc_state, 4U);
  ASSERT_EQ(dc.aeb_event, 1U);
  ASSERT_NEAR(dc.accel_min_mps2, -2.4f, 0.05f);
  ASSERT_NEAR(dc.accel_max_mps2, 1.2f, 0.05f);

  FsdCanPacket das_st_pkt = make_0x39b(FSD_AP_ACTIVE_FSD, 10U, 3U, 2U, 1U, 120U, 14U, 1000U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&das_st_pkt));
  FsdDasStatusMsg ds = {0};
  ASSERT_TRUE(fsd_decode_das_status(&das_st_pkt, &ds));
  ASSERT_EQ(ds.autopilot_state, FSD_AP_ACTIVE_FSD);
  ASSERT_EQ(ds.auto_lane_change_state, 10U);
  ASSERT_EQ(ds.hands_on_state, 3U);
  ASSERT_EQ(ds.blindspot_left, 2U);
  ASSERT_EQ(ds.blindspot_right, 1U);
  ASSERT_EQ(ds.fused_speed_limit_kph, 120U);

  FsdCanPacket spd = make_0x257(25.0f, true, 7U, 1000U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&spd));
  FsdDiSpeedMsg s = {0};
  ASSERT_TRUE(fsd_decode_di_speed(&spd, &s));
  ASSERT_NEAR(s.speed_mps, 25.0f, 0.05f);
  ASSERT_TRUE(s.gas_pressed);

  FsdCanPacket espb = make_0x155(25.0f, true, false, 6U, 1000U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&espb));
  FsdEspBMsg eb = {0};
  ASSERT_TRUE(fsd_decode_esp_b(&espb, &eb));
  ASSERT_NEAR(eb.speed_mps, 25.0f, 0.2f);
  ASSERT_TRUE(eb.wheel_speeds_qf);
  ASSERT_TRUE(!eb.standstill);

  FsdCanPacket ui = make_0x311(2U, 0U, true, false, 4U, 1000U);
  ASSERT_TRUE(fsd_tesla_verify_checksum(&ui));
  FsdUiWarningMsg uw = {0};
  ASSERT_TRUE(fsd_decode_ui_warning(&ui, &uw));
  ASSERT_TRUE(uw.left_blinker);
  ASSERT_TRUE(!uw.right_blinker);
  ASSERT_TRUE(!uw.seatbelt_unlatched);
  ASSERT_TRUE(!uw.door_open);
}

int main(void) {
  test_steering_protocols_and_inplace_encode();
  test_epas_and_longitudinal_decoders();
  printf("test_tesla_can: PASS\n");
  return 0;
}
