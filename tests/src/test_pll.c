/*******************************************************************************************************************************
 * @file   test_pll.c
 *
 * @brief  Source file for PLL tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
#include <string.h>

/* Inter-component Headers */
#include "math_utils.h"
#include "pll.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_helpers.h"
#include "test_pll.h"

#define TEST_DT 0.0001f  /**< 10kHz control loop (s) */
#define TEST_STEPS 3000U /**< 0.3s of simulated time */

/* Second order PLL with ωn = 100 rad/s and ζ = 1, kp = 2ζωn and ki = ωn^2 */
static const struct PLLConfig_t s_pll_config = {
  .kp = 200.0f,
  .ki = 10000.0f,
  .max_omega = 2000.0f,
  .filter_alpha = 0.0f,
  .enable_filtering = false,
};

/* Track a rotor spinning at omega, return the final true angle */
static float run_tracking(struct PLLState_t *pll, float omega, float *theta_est, float *omega_est) {
  float theta = 0.0f;
  *theta_est = 0.0f;
  *omega_est = 0.0f;
  for (uint32_t i = 0U; i < TEST_STEPS; i++) {
    theta = normalize_angle(theta + (omega * TEST_DT));
    TEST_ASSERT_EQUAL(UTILS_OK, pll_update(pll, wrap_angle_pm_pi(theta - *theta_est), TEST_DT, theta_est, omega_est));
  }
  return theta;
}

static void test_pll_tracks_beyond_old_integrator_limit(void) {
  struct PLLState_t pll;
  pll_init(&pll, &s_pll_config);

  /* The old integrator was clamped to 50 rad/s, so it could never lock to 500 */
  const float omega = 500.0f;
  float theta_est, omega_est;
  float theta = run_tracking(&pll, omega, &theta_est, &omega_est);

  TEST_ASSERT_FLOAT_WITHIN(1.0f, omega, omega_est);
  TEST_ASSERT_TRUE(theta_est >= 0.0f && theta_est < MATH_TWO_PI);

  /* The output is the prediction for the next sample, so compare against θ one step ahead */
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_LOOSE, 0.0f, wrap_angle_pm_pi((theta + omega * TEST_DT) - theta_est));
  TEST_ASSERT_TRUE(pll.is_converged);
}

static void test_pll_tracks_reverse(void) {
  struct PLLState_t pll;
  pll_init(&pll, &s_pll_config);

  float theta_est, omega_est;
  run_tracking(&pll, -500.0f, &theta_est, &omega_est);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, -500.0f, omega_est);
}

static void test_pll_angle_continuous_across_wrap(void) {
  struct PLLState_t pll;
  pll_init(&pll, &s_pll_config);

  /* Locked at 500 rad/s the angle moves 0.05 rad per step, a wrap must not look like a jump */
  float theta_est, omega_est;
  float theta = run_tracking(&pll, 500.0f, &theta_est, &omega_est);
  uint32_t wraps = 0U;
  for (uint32_t i = 0U; i < 500U; i++) {
    float prev = theta_est;
    theta = normalize_angle(theta + (500.0f * TEST_DT));
    pll_update(&pll, wrap_angle_pm_pi(theta - theta_est), TEST_DT, &theta_est, &omega_est);
    TEST_ASSERT_TRUE(theta_est >= 0.0f && theta_est < MATH_TWO_PI);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 500.0f * TEST_DT, wrap_angle_pm_pi(theta_est - prev));
    wraps += (theta_est < prev) ? 1U : 0U;
  }
  TEST_ASSERT_TRUE(wraps > 0U);
}

static void test_pll_speed_clamped(void) {
  struct PLLState_t pll;
  pll_init(&pll, &s_pll_config);

  /* Rotor faster than max_omega, the estimate saturates instead of running away */
  float theta = 0.0f, theta_est = 0.0f, omega_est = 0.0f;
  for (uint32_t i = 0U; i < TEST_STEPS; i++) {
    theta = normalize_angle(theta + (5000.0f * TEST_DT));
    pll_update(&pll, wrap_angle_pm_pi(theta - theta_est), TEST_DT, &theta_est, &omega_est);
    TEST_ASSERT_TRUE(fabsf(omega_est) <= s_pll_config.max_omega);
    TEST_ASSERT_TRUE(fabsf(pll.integrator) <= s_pll_config.max_omega);
  }
}

static void test_pll_speed_filter(void) {
  struct PLLConfig_t config = s_pll_config;
  config.enable_filtering = true;
  config.filter_alpha = 0.9f;

  struct PLLState_t pll;
  pll_init(&pll, &config);

  /* Raw speed is kp*e + ki*e*dt, the first filtered output keeps only 10% of it */
  float theta_est, omega_est;
  const float error = 0.1f;
  pll_update(&pll, error, TEST_DT, &theta_est, &omega_est);
  float raw = (config.kp * error) + (config.ki * error * TEST_DT);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.1f * raw, omega_est);

  /* The angle integrates the unfiltered speed, filtering inside the loop would add lag */
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, raw * TEST_DT, theta_est);
}

static void test_pll_error_clamped_to_pi(void) {
  struct PLLState_t pll;
  pll_init(&pll, &s_pll_config);

  float theta_est, omega_est;
  pll_update(&pll, 10.0f, TEST_DT, &theta_est, &omega_est);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, MATH_PI, pll.max_error);
  TEST_ASSERT_FALSE(pll.is_converged);
}

static void test_pll_rejects_bad_args(void) {
  struct PLLState_t pll;
  float theta, omega;
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, pll_init(NULL, &s_pll_config));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, pll_init(&pll, NULL));

  pll_init(&pll, &s_pll_config);
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, pll_update(&pll, 0.1f, 0.0f, &theta, &omega));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, pll_update(&pll, 0.1f, -TEST_DT, &theta, &omega));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, pll_update(&pll, 0.1f, TEST_DT, NULL, &omega));
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, pll_update(NULL, 0.1f, TEST_DT, &theta, &omega));
}

static void test_pll_uninitialized(void) {
  struct PLLState_t pll;
  memset(&pll, 0, sizeof(pll));
  float theta, omega;
  TEST_ASSERT_EQUAL(UTILS_UNINITIALIZED, pll_update(&pll, 0.1f, TEST_DT, &theta, &omega));
}

void run_pll_tests(void) {
  RUN_TEST(test_pll_tracks_beyond_old_integrator_limit);
  RUN_TEST(test_pll_tracks_reverse);
  RUN_TEST(test_pll_angle_continuous_across_wrap);
  RUN_TEST(test_pll_speed_clamped);
  RUN_TEST(test_pll_speed_filter);
  RUN_TEST(test_pll_error_clamped_to_pi);
  RUN_TEST(test_pll_rejects_bad_args);
  RUN_TEST(test_pll_uninitialized);
}
