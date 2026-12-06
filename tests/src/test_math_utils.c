/*******************************************************************************************************************************
 * @file   test_math_utils.c
 *
 * @brief  Source file for math utility tests
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>

/* Inter-component Headers */
#include "math_utils.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_helpers.h"
#include "test_math_utils.h"

#define NUM_SWEEP_SAMPLES 997U /**< Prime count so the sweep does not land on multiples of π */
#define SWEEP_SPAN 100.0f      /**< Sweep from -SPAN to +SPAN radians */

/* Angle i of an evenly spaced sweep across [-SWEEP_SPAN, SWEEP_SPAN] */
static float sweep_angle(uint32_t i) {
  return -SWEEP_SPAN + ((2.0f * SWEEP_SPAN * (float)i) / (float)(NUM_SWEEP_SAMPLES - 1U));
}

static void test_clamp_between(void) {
  TEST_ASSERT_EQUAL_FLOAT(7.0f, clamp(7.0f, 1.0f, 9.0f));
}

static void test_clamp_above_max(void) {
  TEST_ASSERT_EQUAL_FLOAT(9.0f, clamp(10.0f, 1.0f, 9.0f));
}

static void test_clamp_below_min(void) {
  TEST_ASSERT_EQUAL_FLOAT(1.0f, clamp(0.5f, 1.0f, 9.0f));
}

static void test_clamp_at_bounds(void) {
  TEST_ASSERT_EQUAL_FLOAT(9.0f, clamp(9.0f, 1.0f, 9.0f));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, clamp(1.0f, 1.0f, 9.0f));
}

static void test_clamp_negative_range(void) {
  TEST_ASSERT_EQUAL_FLOAT(-5.0f, clamp(-7.0f, -5.0f, -1.0f));
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, clamp(3.0f, -5.0f, -1.0f));
}

static void test_normalize_angle_large_input(void) {
  /* The old while loop took ~16 million iterations for 1e8 rad */
  float angle = normalize_angle(1.0e8f);
  TEST_ASSERT_TRUE(angle >= 0.0f && angle < MATH_TWO_PI);
}

static void test_normalize_angle_negative(void) {
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, MATH_TWO_PI - 1.0f, normalize_angle(-1.0f));
  TEST_ASSERT_TRUE(normalize_angle(-1e-9f) < MATH_TWO_PI);
}

static void test_normalize_angle_in_range_unchanged(void) {
  TEST_ASSERT_EQUAL_FLOAT(1.0f, normalize_angle(1.0f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, normalize_angle(0.0f));
}

static void test_normalize_angle_two_pi_is_zero(void) {
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_EXACT, 0.0f, normalize_angle(MATH_TWO_PI));
}

static void test_normalize_angle_sweep_keeps_direction(void) {
  /* Every output is in [0, 2π) and points the same way as the input */
  for (uint32_t i = 0U; i < NUM_SWEEP_SAMPLES; i++) {
    float in = sweep_angle(i);
    float out = normalize_angle(in);
    TEST_ASSERT_TRUE(out >= 0.0f && out < MATH_TWO_PI);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, sinf(in), sinf(out));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, cosf(in), cosf(out));
  }
}

static void test_wrap_angle_pm_pi(void) {
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, -1.0f, wrap_angle_pm_pi(MATH_TWO_PI - 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 1.0f, wrap_angle_pm_pi(1.0f));
}

static void test_wrap_angle_pm_pi_at_pi(void) {
  /* π and -π are the same angle, either is fine as long as the magnitude is π */
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, MATH_PI, fabsf(wrap_angle_pm_pi(MATH_PI)));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, MATH_PI, fabsf(wrap_angle_pm_pi(-MATH_PI)));
}

static void test_wrap_angle_pm_pi_sweep(void) {
  for (uint32_t i = 0U; i < NUM_SWEEP_SAMPLES; i++) {
    float in = sweep_angle(i);
    float out = wrap_angle_pm_pi(in);
    TEST_ASSERT_TRUE(out >= -MATH_PI - TEST_TOL_TIGHT && out <= MATH_PI + TEST_TOL_TIGHT);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, sinf(in), sinf(out));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, cosf(in), cosf(out));
  }
}

static void test_mech_to_elec_angle(void) {
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 4.0f, mech_to_elec_angle(1.0f, 4U));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 8.0f - MATH_TWO_PI, mech_to_elec_angle(2.0f, 4U));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, MATH_TWO_PI - 0.5f, mech_to_elec_angle(-0.5f, 1U));
}

static void test_fast_sin_cos_matches_libm(void) {
  for (uint32_t i = 0U; i < NUM_SWEEP_SAMPLES; i++) {
    float angle = sweep_angle(i);
    float s, c;
    fast_sin_cos(angle, &s, &c);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, sinf(angle), s);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, cosf(angle), c);
  }
}

void run_math_utils_tests(void) {
  RUN_TEST(test_clamp_between);
  RUN_TEST(test_clamp_above_max);
  RUN_TEST(test_clamp_below_min);
  RUN_TEST(test_clamp_at_bounds);
  RUN_TEST(test_clamp_negative_range);
  RUN_TEST(test_normalize_angle_large_input);
  RUN_TEST(test_normalize_angle_negative);
  RUN_TEST(test_normalize_angle_in_range_unchanged);
  RUN_TEST(test_normalize_angle_two_pi_is_zero);
  RUN_TEST(test_normalize_angle_sweep_keeps_direction);
  RUN_TEST(test_wrap_angle_pm_pi);
  RUN_TEST(test_wrap_angle_pm_pi_at_pi);
  RUN_TEST(test_wrap_angle_pm_pi_sweep);
  RUN_TEST(test_mech_to_elec_angle);
  RUN_TEST(test_fast_sin_cos_matches_libm);
}
