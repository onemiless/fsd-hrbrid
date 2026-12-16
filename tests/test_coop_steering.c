#include "tests/test_helpers.h"

static void test_deadzone_and_speed_caps(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  ASSERT_NEAR(fsd_coop_override_cap_deg(&cfg, 0.0f), 15.0f, 0.01f);
  ASSERT_NEAR(fsd_coop_override_cap_deg(&cfg, 25.0f), 5.0f, 0.01f);
  ASSERT_NEAR(fsd_coop_override_cap_deg(&cfg, 33.333f), 4.0f, 0.01f);
  ASSERT_NEAR(fsd_coop_override_cap_deg(&cfg, 40.0f), 4.0f, 0.01f);

  FsdCoopState st = {0};
  fsd_coop_reset(&st, 2.0f);
  /* Inside deadzone (0.4 Nm <= 0.5 Nm) -> zero override */
  const float out = fsd_coop_step(&st, &cfg, 2.0f, 0.4f, 20.0f, 20.0f, false);
  ASSERT_NEAR(out, 2.0f, 0.01f);
  ASSERT_NEAR(st.angle_override_deg, 0.0f, 0.001f);
}

static void test_highway_coop_cap_and_smooth_return(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdCoopState st = {0};
  const float v_mps = 25.0f; /* 90 km/h: cap = 5.0 deg */
  fsd_coop_reset(&st, 1.0f);

  float prev_out = 1.0f;
  for (int i = 0; i < 60; i++) {
    const float out = fsd_coop_step(&st, &cfg, 1.0f, 2.0f, v_mps, v_mps, false);
    ASSERT_TRUE(fsd_iso_verify_angle_deg(out, prev_out, v_mps));
    ASSERT_TRUE(st.angle_override_deg >= 0.0f);
    ASSERT_TRUE(st.angle_override_deg <= 5.001f);
    prev_out = out;
  }
  ASSERT_TRUE(st.angle_override_deg > 2.0f);

  /* Driver releases wheel -> smooth finite convergence back to 0 within ISO jerk limits */
  for (int i = 0; i < 150; i++) {
    const float out = fsd_coop_step(&st, &cfg, 1.0f, 0.0f, v_mps, v_mps, true);
    ASSERT_TRUE(fsd_iso_verify_angle_deg(out, prev_out, v_mps));
    prev_out = out;
  }
  ASSERT_NEAR(st.angle_override_deg, 0.0f, 0.001f);
  ASSERT_NEAR(prev_out, 1.0f, 0.05f);
}

static void test_same_direction_fsd_never_freezes_centering(void) {
  /* Matches dev-sp-npu fix 6ede73d: centering toward 0 must never be frozen by a same-direction planner step */
  const float slew_step = -0.2f;       /* centering down toward 0 */
  const float fsd_step = -0.2f;        /* FSD also steering negative */
  const float override_torque = -0.8f;
  const float angle_override = 3.0f;   /* positive override centering toward 0 */
  const float adj = fsd_coop_adjust_slew_for_fsd(slew_step, fsd_step, override_torque, angle_override, 2.0f);
  ASSERT_NEAR(adj, slew_step, 0.0001f);

  /* Growing away from 0 in same direction subtracts FSD overlap */
  const float away = fsd_coop_adjust_slew_for_fsd(0.2f, 0.1f, 0.8f, 3.0f, 2.0f);
  ASSERT_NEAR(away, 0.1f, 0.0001f);
}

static void test_standstill_no_nan_and_anti_windup(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  FsdCoopState st = {0};
  fsd_coop_reset(&st, 0.0f);
  const float out = fsd_coop_step(&st, &cfg, 0.0f, 1.5f, 0.0f, 0.0f, false);
  ASSERT_TRUE(isfinite(out));
  ASSERT_TRUE(isfinite(st.angle_override_deg));

  /* Anti-windup pulls positive override down when saturated positively */
  const float unwound = fsd_coop_unwind_saturation(4.0f, 1.5f);
  ASSERT_NEAR(unwound, 2.5f, 0.001f);
}

int main(void) {
  test_deadzone_and_speed_caps();
  test_highway_coop_cap_and_smooth_return();
  test_same_direction_fsd_never_freezes_centering();
  test_standstill_no_nan_and_anti_windup();
  printf("test_coop_steering: PASS\n");
  return 0;
}
