/*******************************************************************************************************************************
 * @file   test_transforms.c
 *
 * @brief  Source file for Clarke/Park transform and SVPWM tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>

/* Inter-component Headers */
#include "math_utils.h"
#include "svpwm.h"
#include "transform_utils.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_transforms.h"

#define NUM_ANGLE_SAMPLES 360U /**< Angles swept in the SVPWM tests */

void test_park_inverse_park_round_trip() {
  float d, q, alpha, beta;
  park_transform(1.0f, 2.0f, 0.7f, &d, &q);
  inverse_park_transform(d, q, 0.7f, &alpha, &beta);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, alpha);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, beta);
}

void test_clarke_3phase_rejects_common_mode() {
  float alpha_balanced, beta_balanced, alpha_offset, beta_offset;

  /* A shared offset on all three sensors is not a real current and must not show up in αβ */
  clarke_transform_3phase(1.0f, -0.5f, -0.5f, &alpha_balanced, &beta_balanced);
  clarke_transform_3phase(1.3f, -0.2f, -0.2f, &alpha_offset, &beta_offset);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, alpha_balanced, alpha_offset);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, beta_balanced, beta_offset);
}

void test_svpwm_duties_in_range_at_max() {
  /* The old clamp at 1.0 let T0 go negative, so duties left [0, 1] */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    float theta = (MATH_TWO_PI * (float)i) / (float)NUM_ANGLE_SAMPLES;
    float da, db, dc;
    TEST_ASSERT_EQUAL(UTILS_OK, svpwm_generate(theta, 1.0f, &da, &db, &dc));
    TEST_ASSERT_TRUE(da >= -1e-6f && da <= 1.0f + 1e-6f);
    TEST_ASSERT_TRUE(db >= -1e-6f && db <= 1.0f + 1e-6f);
    TEST_ASSERT_TRUE(dc >= -1e-6f && dc <= 1.0f + 1e-6f);
  }
}

void test_svpwm_alpha_beta_line_voltages() {
  const float v_bus = 24.0f;
  const float v_mag = 10.0f; /* Under the 24 / sqrt(3) = 13.9V linear limit */

  /* Duty differences times the bus must reproduce the commanded line voltages at every angle */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    float theta = (MATH_TWO_PI * (float)i) / (float)NUM_ANGLE_SAMPLES;
    float v_alpha = v_mag * cosf(theta);
    float v_beta = v_mag * sinf(theta);
    float da, db, dc;
    TEST_ASSERT_EQUAL(UTILS_OK, svpwm_generate_alpha_beta(v_alpha, v_beta, v_bus, &da, &db, &dc));

    float va = v_alpha;
    float vb = (-0.5f * v_alpha) + (SQRT3_OVER_2 * v_beta);
    float vc = (-0.5f * v_alpha) - (SQRT3_OVER_2 * v_beta);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, va - vb, (da - db) * v_bus);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, vb - vc, (db - dc) * v_bus);
  }
}

void test_svpwm_alpha_beta_rejects_zero_bus() {
  float da, db, dc;
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, svpwm_generate_alpha_beta(1.0f, 0.0f, 0.0f, &da, &db, &dc));
}

void run_transforms_tests() {
  RUN_TEST(test_park_inverse_park_round_trip);
  RUN_TEST(test_clarke_3phase_rejects_common_mode);
  RUN_TEST(test_svpwm_duties_in_range_at_max);
  RUN_TEST(test_svpwm_alpha_beta_line_voltages);
  RUN_TEST(test_svpwm_alpha_beta_rejects_zero_bus);
}
