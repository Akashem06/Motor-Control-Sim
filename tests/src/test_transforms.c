/*******************************************************************************************************************************
 * @file   test_transforms.c
 *
 * @brief  Source file for Clarke and Park transform tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>

/* Inter-component Headers */
#include "math_utils.h"
#include "transform_utils.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_helpers.h"
#include "test_transforms.h"

#define NUM_ANGLE_SAMPLES 360U /**< Angles swept per revolution */
#define TEST_AMPLITUDE 5.0f    /**< Phase current amplitude (A) */

/* Angle i of an evenly spaced sweep across one revolution */
static float sample_angle(uint32_t i) {
  return (MATH_TWO_PI * (float)i) / (float)NUM_ANGLE_SAMPLES;
}

/* Balanced three phase set with the given amplitude, phase A at angle theta */
static void balanced_phases(float amplitude, float theta, float *ia, float *ib, float *ic) {
  *ia = amplitude * cosf(theta);
  *ib = amplitude * cosf(theta - (MATH_TWO_PI / 3.0f));
  *ic = amplitude * cosf(theta + (MATH_TWO_PI / 3.0f));
}

static void test_park_inverse_park_round_trip(void) {
  float d, q, alpha, beta;
  park_transform(1.0f, 2.0f, 0.7f, &d, &q);
  inverse_park_transform(d, q, 0.7f, &alpha, &beta);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 1.0f, alpha);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 2.0f, beta);
}

static void test_park_quarter_turn(void) {
  /* A vector on β seen from a rotor at 90 degrees lies on d */
  float d, q;
  TEST_ASSERT_EQUAL(UTILS_OK, park_transform(0.0f, 1.0f, MATH_PI / 2.0f, &d, &q));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 1.0f, d);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.0f, q);
}

static void test_park_rotating_vector_is_constant(void) {
  /* A vector rotating with the rotor, leading it by 60 degrees, looks fixed in dq */
  const float lead = MATH_PI_OVER_3;
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    float theta = sample_angle(i);
    float d, q;
    park_transform(TEST_AMPLITUDE * cosf(theta + lead), TEST_AMPLITUDE * sinf(theta + lead), theta, &d, &q);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, TEST_AMPLITUDE * cosf(lead), d);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, TEST_AMPLITUDE * sinf(lead), q);
  }
}

static void test_clarke_3phase_rejects_common_mode(void) {
  float alpha_balanced, beta_balanced, alpha_offset, beta_offset;

  /* A shared offset on all three sensors is not a real current and must not show up in αβ */
  clarke_transform_3phase(1.0f, -0.5f, -0.5f, &alpha_balanced, &beta_balanced);
  clarke_transform_3phase(1.3f, -0.2f, -0.2f, &alpha_offset, &beta_offset);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, alpha_balanced, alpha_offset);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, beta_balanced, beta_offset);
}

static void test_clarke_balanced_set_is_rotating_vector(void) {
  /* Amplitude invariant, a balanced set of amplitude I becomes I at angle θ for both variants */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    float theta = sample_angle(i);
    float ia, ib, ic, alpha2, beta2, alpha3, beta3;
    balanced_phases(TEST_AMPLITUDE, theta, &ia, &ib, &ic);

    clarke_transform_2phase(ia, ib, &alpha2, &beta2);
    clarke_transform_3phase(ia, ib, ic, &alpha3, &beta3);

    TEST_ASSERT_FLOAT_WITHIN(1e-3f, TEST_AMPLITUDE * cosf(theta), alpha2);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, TEST_AMPLITUDE * sinf(theta), beta2);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, alpha2, alpha3);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, beta2, beta3);
  }
}

static void test_clarke_park_chain_gives_dc(void) {
  /* Phase currents in sync with the rotor become constant id and iq, the whole point of FOC */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    float theta = sample_angle(i);
    float ia, ib, ic, alpha, beta, d, q;
    balanced_phases(TEST_AMPLITUDE, theta + (MATH_PI / 2.0f), &ia, &ib, &ic);
    clarke_transform_3phase(ia, ib, ic, &alpha, &beta);
    park_transform(alpha, beta, theta, &d, &q);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, d);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, TEST_AMPLITUDE, q);
  }
}

static void test_transforms_reject_null(void) {
  float out;
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, clarke_transform_2phase(1.0f, 0.0f, NULL, &out));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, clarke_transform_2phase(1.0f, 0.0f, &out, NULL));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, clarke_transform_3phase(1.0f, 0.0f, 0.0f, NULL, &out));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, park_transform(1.0f, 0.0f, 0.0f, &out, NULL));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, inverse_park_transform(1.0f, 0.0f, 0.0f, NULL, &out));
}

void run_transforms_tests(void) {
  RUN_TEST(test_park_inverse_park_round_trip);
  RUN_TEST(test_park_quarter_turn);
  RUN_TEST(test_park_rotating_vector_is_constant);
  RUN_TEST(test_clarke_3phase_rejects_common_mode);
  RUN_TEST(test_clarke_balanced_set_is_rotating_vector);
  RUN_TEST(test_clarke_park_chain_gives_dc);
  RUN_TEST(test_transforms_reject_null);
}
