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
  ASSERT_EQ(st.limit_flags, 0U);
  ASSERT_NEAR(st.angle_override_deg, 0.0f, 0.001f);
  fsd_coop_reset(&st, 0.0f);
  for (int i = 0; i < 10; i++) {
    (void)fsd_coop_step(&st, &cfg, 0.0f, 2.0f, 0.5f, 0.5f, false);
  }
  ASSERT_TRUE((st.limit_flags & 1U) != 0U);
  fsd_coop_reset(&st, 0.0f);
  ASSERT_EQ(st.limit_flags, 0U);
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
  ASSERT_EQ(st.limit_flags, 0U);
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


static void test_return_compensates_opposing_plan(void) {
  const FsdHybridConfig cfg = fsd_config_default_m3();
  for (int sign = -1; sign <= 1; sign += 2) {
    FsdCoopState st = {0};
    fsd_coop_reset_with_tx_ref(&st, 0.0f, (float)sign * 12.0f);
    st.angle_override_deg = st.out_angle_last_deg;
    const float neutral = 12.0f / fsd_coop_torque_to_angle(&cfg, 2.0f);
    const float expected = 12.0f - neutral * (125.0f * 0.02f + 1.0f / 2.0f);
    (void)fsd_coop_step(&st, &cfg, (float)sign, 0.0f, 2.0f, 2.0f, true);
    ASSERT_NEAR((float)sign * st.angle_override_deg, expected, 0.0001f);
    for (int i = 0; i < 210; i++) {
      (void)fsd_coop_step(&st, &cfg, (float)sign, 2.0f, 2.0f, 2.0f, true);
      ASSERT_TRUE((float)sign * st.angle_override_deg >= 0.0f);
    }
    ASSERT_EQ(st.angle_override_deg, 0.0f);
  }
}


static void test_nonfinite_config_and_verifier_rejected(void) {
  const float bad_vals[3] = {NAN, INFINITY, -INFINITY};
  for (int k = 0; k < 3; k++) {
    FsdHybridConfig cfg = fsd_config_default_m3();
    cfg.deadzone_nm = bad_vals[k];
    fsd_config_seal(&cfg);
    ASSERT_TRUE(!fsd_config_validate(&cfg));

    cfg = fsd_config_default_m3();
    cfg.min_return_rate_deg_s = bad_vals[k];
    fsd_config_seal(&cfg);
    ASSERT_TRUE(!fsd_config_validate(&cfg));

    cfg = fsd_config_default_m3();
    cfg.override_cap_deg[2] = bad_vals[k];
    fsd_config_seal(&cfg);
    ASSERT_TRUE(!fsd_config_validate(&cfg));

    cfg = fsd_config_default_m3();
    cfg.override_cap_speeds_mps[4] = bad_vals[k];
    fsd_config_seal(&cfg);
    ASSERT_TRUE(!fsd_config_validate(&cfg));

    /* Verifiers reject NaN/Inf in any argument */
    ASSERT_TRUE(!fsd_iso_verify_angle_deg(bad_vals[k], 0.0f, 20.0f));
    ASSERT_TRUE(!fsd_iso_verify_angle_deg(0.0f, bad_vals[k], 20.0f));
    ASSERT_TRUE(!fsd_iso_verify_angle_deg(0.0f, 0.0f, bad_vals[k]));
    ASSERT_TRUE(!fsd_iso_verify_angle_01deg(0, 0, 20000U, bad_vals[k]));

    /* Clamp never propagates NaN/Inf */
    ASSERT_TRUE(isfinite(fsd_iso_clamp_angle_deg(bad_vals[k], 1.0f, 20.0f)));
    ASSERT_NEAR(fsd_iso_clamp_angle_deg(bad_vals[k], 1.0f, 20.0f), 1.0f, 0.0001f);
    ASSERT_TRUE(isfinite(fsd_iso_clamp_angle_deg(1.0f, 1.0f, bad_vals[k])));
  }
  ASSERT_TRUE(fsd_config_validate(&(FsdHybridConfig){0}) == false);
  const FsdHybridConfig good = fsd_config_default_m3();
  ASSERT_TRUE(fsd_config_validate(&good));
}

static void test_integer_iso_verifier_dt_scaling(void) {
  float max_a = 0.0f;
  float max_d = 0.0f;
  fsd_iso_angle_bounds_deg(25.0f, &max_a, &max_d);
  const int32_t a01 = (int32_t)(max_a * 10.0f) + 1;
  const int32_t d01 = (int32_t)(max_d * 10.0f) + 1;

  ASSERT_TRUE(fsd_iso_verify_angle_01deg(d01, 0, 20000U, 25.0f));
  ASSERT_TRUE(!fsd_iso_verify_angle_01deg(d01 + 1, 0, 20000U, 25.0f));
  ASSERT_TRUE(fsd_iso_verify_angle_01deg(a01, a01 - 1, 20000U, 25.0f));
  ASSERT_TRUE(!fsd_iso_verify_angle_01deg(a01 + 1, a01, 20000U, 25.0f));
  /* dt == 0 is always rejected */
  ASSERT_TRUE(!fsd_iso_verify_angle_01deg(0, 0, 0U, 25.0f));
  /* Stale gap never relaxes the single-step bound */
  ASSERT_TRUE(!fsd_iso_verify_angle_01deg(d01 + 1, 0, 1000000U, 25.0f));
  /* Early frame (10 ms) gets a proportionally tighter step */
  ASSERT_TRUE(!fsd_iso_verify_angle_01deg(d01, 0, 10000U, 25.0f));
  ASSERT_TRUE(fsd_iso_verify_angle_01deg((int32_t)(max_d * 5.0f), 0, 10000U, 25.0f));
}

int main(void) {
  test_deadzone_and_speed_caps();
  test_return_compensates_opposing_plan();
  test_highway_coop_cap_and_smooth_return();
  test_same_direction_fsd_never_freezes_centering();
  test_standstill_no_nan_and_anti_windup();
  test_nonfinite_config_and_verifier_rejected();
  test_integer_iso_verifier_dt_scaling();
  printf("test_coop_steering: PASS\n");
  return 0;
}
