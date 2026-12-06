/*******************************************************************************************************************************
 * @file   test_svpwm.c
 *
 * @brief  Source file for space vector PWM tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>

/* Inter-component Headers */
#include "math_utils.h"
#include "svpwm.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_helpers.h"
#include "test_svpwm.h"

#define NUM_ANGLE_SAMPLES 360U /**< Angles swept per revolution */
#define DUTY_EPSILON 1e-5f     /**< Rounding allowance on the 0 to 1 duty range */

/* Angle i of an evenly spaced sweep across one revolution */
static float sample_angle(uint32_t i) {
  return (MATH_TWO_PI * (float)i) / (float)NUM_ANGLE_SAMPLES;
}

static void assert_duty_in_range(float duty) {
  TEST_ASSERT_TRUE(duty >= -DUTY_EPSILON && duty <= 1.0f + DUTY_EPSILON);
}

static float max3(float a, float b, float c) {
  return fmaxf(a, fmaxf(b, c));
}

static float min3(float a, float b, float c) {
  return fminf(a, fminf(b, c));
}

static void test_svpwm_duties_in_range_at_max(void) {
  /* The old clamp at 1.0 let T0 go negative, so duties left [0, 1] */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    float da, db, dc;
    TEST_ASSERT_EQUAL(UTILS_OK, svpwm_generate(sample_angle(i), 1.0f, &da, &db, &dc));
    assert_duty_in_range(da);
    assert_duty_in_range(db);
    assert_duty_in_range(dc);
  }
}

static void test_svpwm_zero_vector_is_centered(void) {
  /* No voltage means all three legs sit at 50%, so every line voltage is 0 */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i += 15U) {
    float da, db, dc;
    svpwm_generate(sample_angle(i), 0.0f, &da, &db, &dc);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, da);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, db);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, dc);
  }
}

static void test_svpwm_symmetric_about_half(void) {
  /* Splitting T0 evenly between both zero vectors centers the duties, max + min is always 1 */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    float da, db, dc;
    svpwm_generate(sample_angle(i), 0.6f, &da, &db, &dc);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 1.0f, max3(da, db, dc) + min3(da, db, dc));
  }
}

static void test_svpwm_sector_ordering(void) {
  /* Middle of each 60 degree sector, which leg is highest and which is lowest */
  static const MotorPhase_t highest[6] = { MOTOR_PHASE_A, MOTOR_PHASE_B, MOTOR_PHASE_B, MOTOR_PHASE_C, MOTOR_PHASE_C, MOTOR_PHASE_A };
  static const MotorPhase_t lowest[6] = { MOTOR_PHASE_C, MOTOR_PHASE_C, MOTOR_PHASE_A, MOTOR_PHASE_A, MOTOR_PHASE_B, MOTOR_PHASE_B };

  for (uint8_t sector = 0U; sector < 6U; sector++) {
    float duty[NUM_MOTOR_PHASES];
    float theta = (MATH_PI_OVER_3 * (float)sector) + (MATH_PI_OVER_3 / 2.0f);
    svpwm_generate(theta, 0.5f, &duty[MOTOR_PHASE_A], &duty[MOTOR_PHASE_B], &duty[MOTOR_PHASE_C]);
    TEST_ASSERT_EQUAL_FLOAT(max3(duty[0], duty[1], duty[2]), duty[highest[sector]]);
    TEST_ASSERT_EQUAL_FLOAT(min3(duty[0], duty[1], duty[2]), duty[lowest[sector]]);
  }
}

static void test_svpwm_full_line_voltage_at_limit(void) {
  /* At the linear limit in the middle of sector 0 the zero vectors vanish, A is fully on and C fully off */
  float da, db, dc;
  svpwm_generate(MATH_PI / 6.0f, SVPWM_MAX_LINEAR_MAGNITUDE, &da, &db, &dc);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 1.0f, da);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.0f, dc);
}

static void test_svpwm_over_limit_matches_limit(void) {
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i += 7U) {
    float a1, b1, c1, a2, b2, c2;
    svpwm_generate(sample_angle(i), SVPWM_MAX_LINEAR_MAGNITUDE, &a1, &b1, &c1);
    svpwm_generate(sample_angle(i), 5.0f, &a2, &b2, &c2);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, a1, a2);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, b1, b2);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, c1, c2);
  }
}

static void test_svpwm_negative_magnitude_is_zero_vector(void) {
  float da, db, dc;
  svpwm_generate(1.0f, -0.5f, &da, &db, &dc);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, da);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, db);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, dc);
}

static void test_svpwm_angle_wraps(void) {
  /* θ, θ + 2π and θ - 2π are the same vector */
  float a1, b1, c1, a2, b2, c2, a3, b3, c3;
  svpwm_generate(1.2f, 0.5f, &a1, &b1, &c1);
  svpwm_generate(1.2f + MATH_TWO_PI, 0.5f, &a2, &b2, &c2);
  svpwm_generate(1.2f - MATH_TWO_PI, 0.5f, &a3, &b3, &c3);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, a1, a2);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, b1, b2);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, c1, c2);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, a1, a3);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, b1, b3);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, c1, c3);
}

static void test_svpwm_rejects_null(void) {
  float d;
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, svpwm_generate(0.0f, 0.5f, NULL, &d, &d));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, svpwm_generate(0.0f, 0.5f, &d, NULL, &d));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, svpwm_generate(0.0f, 0.5f, &d, &d, NULL));
}

static void test_svpwm_alpha_beta_line_voltages(void) {
  const float v_mag = 10.0f; /* Under the 24 / sqrt(3) = 13.9V linear limit */

  /* Duty differences times the bus must reproduce the commanded line voltages at every angle */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    float theta = sample_angle(i);
    float v_alpha = v_mag * cosf(theta);
    float v_beta = v_mag * sinf(theta);
    float da, db, dc;
    TEST_ASSERT_EQUAL(UTILS_OK, svpwm_generate_alpha_beta(v_alpha, v_beta, TEST_BUS_VOLTAGE, &da, &db, &dc));

    float va = v_alpha;
    float vb = (-0.5f * v_alpha) + (SQRT3_OVER_2 * v_beta);
    float vc = (-0.5f * v_alpha) - (SQRT3_OVER_2 * v_beta);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_LOOSE, va - vb, (da - db) * TEST_BUS_VOLTAGE);
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_LOOSE, vb - vc, (db - dc) * TEST_BUS_VOLTAGE);
  }
}

static void test_svpwm_alpha_beta_over_limit_stays_in_range(void) {
  /* Asking for the whole bus is past Vbus / sqrt(3), the modulator must saturate cleanly */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i += 5U) {
    float theta = sample_angle(i);
    float da, db, dc;
    TEST_ASSERT_EQUAL(UTILS_OK, svpwm_generate_alpha_beta(TEST_BUS_VOLTAGE * cosf(theta), TEST_BUS_VOLTAGE * sinf(theta), TEST_BUS_VOLTAGE, &da, &db, &dc));
    assert_duty_in_range(da);
    assert_duty_in_range(db);
    assert_duty_in_range(dc);
  }
}

static void test_svpwm_alpha_beta_rejects_bad_bus(void) {
  float da, db, dc;
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, svpwm_generate_alpha_beta(1.0f, 0.0f, 0.0f, &da, &db, &dc));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, svpwm_generate_alpha_beta(1.0f, 0.0f, -24.0f, &da, &db, &dc));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, svpwm_generate_alpha_beta(1.0f, 0.0f, NAN, &da, &db, &dc));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, svpwm_generate_alpha_beta(1.0f, 0.0f, TEST_BUS_VOLTAGE, NULL, &db, &dc));
}

void run_svpwm_tests(void) {
  RUN_TEST(test_svpwm_duties_in_range_at_max);
  RUN_TEST(test_svpwm_zero_vector_is_centered);
  RUN_TEST(test_svpwm_symmetric_about_half);
  RUN_TEST(test_svpwm_sector_ordering);
  RUN_TEST(test_svpwm_full_line_voltage_at_limit);
  RUN_TEST(test_svpwm_over_limit_matches_limit);
  RUN_TEST(test_svpwm_negative_magnitude_is_zero_vector);
  RUN_TEST(test_svpwm_angle_wraps);
  RUN_TEST(test_svpwm_rejects_null);
  RUN_TEST(test_svpwm_alpha_beta_line_voltages);
  RUN_TEST(test_svpwm_alpha_beta_over_limit_stays_in_range);
  RUN_TEST(test_svpwm_alpha_beta_rejects_bad_bus);
}
