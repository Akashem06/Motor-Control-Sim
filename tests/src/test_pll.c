/*******************************************************************************************************************************
 * @file   test_pll.c
 *
 * @brief  Source file for PLL and back-EMF PLL observer tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
#include <string.h>

/* Inter-component Headers */
#include "backemf_pll_observer.h"
#include "foc_observer.h"
#include "math_utils.h"
#include "pll.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_pll.h"

#define TEST_DT 0.0001f         /**< 10kHz control loop (s) */
#define TEST_STEPS 3000U        /**< 0.3s of simulated time */
#define TEST_FLUX_LINKAGE 0.01f /**< Magnet flux linkage (Wb) */

/* Second order PLL with ωn = 100 rad/s and ζ = 1, kp = 2ζωn and ki = ωn^2 */
static const struct PLLConfig_t s_pll_config = {
  .kp = 200.0f,
  .ki = 10000.0f,
  .max_omega = 2000.0f,
  .filter_alpha = 0.0f,
  .enable_filtering = false,
};

void test_pll_tracks_beyond_old_integrator_limit() {
  struct PLLState_t pll;
  pll_init(&pll, &s_pll_config);

  /* The old integrator was clamped to 50 rad/s, so it could never lock to 500 */
  const float omega = 500.0f;
  float theta = 0.0f, theta_est = 0.0f, omega_est = 0.0f;
  for (uint32_t i = 0U; i < TEST_STEPS; i++) {
    theta = normalize_angle(theta + omega * TEST_DT);
    pll_update(&pll, wrap_angle_pm_pi(theta - theta_est), TEST_DT, &theta_est, &omega_est);
  }

  TEST_ASSERT_FLOAT_WITHIN(1.0f, omega, omega_est);
  TEST_ASSERT_TRUE(theta_est >= 0.0f && theta_est < MATH_TWO_PI);

  /* The output is the prediction for the next sample, so compare against θ one step ahead */
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, wrap_angle_pm_pi((theta + omega * TEST_DT) - theta_est));
}

void test_pll_rejects_bad_dt() {
  struct PLLState_t pll;
  float theta, omega;
  pll_init(&pll, &s_pll_config);
  TEST_ASSERT_EQUAL(UTILS_INVALID_ARGS, pll_update(&pll, 0.1f, 0.0f, &theta, &omega));
}

/* Feed the observer an ideal PMSM BEMF e = ω*λ*[-sin(θ), cos(θ)] with no current, then check it locks */
static void run_observer_lock(float omega) {
  static const struct BackEMFPLLConfig_t config = {
    .pll_cfg = { .kp = 200.0f, .ki = 10000.0f, .max_omega = 2000.0f, .filter_alpha = 0.0f, .enable_filtering = false },
    .Rs = 0.5f,
    .Ls = 0.0005f,
    .lambda_pm = TEST_FLUX_LINKAGE,
  };

  struct FOCObserver_t observer;
  memset(&observer, 0, sizeof(observer));
  TEST_ASSERT_EQUAL(MOTOR_OK, foc_observer_backemf_pll_create_driver(&observer, &config));
  TEST_ASSERT_EQUAL(MOTOR_OK, observer.driver.init(&observer));

  float theta = 1.0f, theta_est = 0.0f, omega_est = 0.0f;
  for (uint32_t i = 0U; i < TEST_STEPS; i++) {
    theta = normalize_angle(theta + omega * TEST_DT);
    float v_alpha = -omega * TEST_FLUX_LINKAGE * sinf(theta);
    float v_beta = omega * TEST_FLUX_LINKAGE * cosf(theta);
    TEST_ASSERT_EQUAL(MOTOR_OK, observer.driver.update(&observer, v_alpha, v_beta, 0.0f, 0.0f, TEST_DT, &theta_est, &omega_est));
  }

  TEST_ASSERT_FLOAT_WITHIN(0.02f * fabsf(omega), omega, omega_est);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, wrap_angle_pm_pi(theta - theta_est));
}

void test_observer_locks_forward() {
  run_observer_lock(300.0f);
}

void test_observer_locks_reverse() {
  run_observer_lock(-300.0f);
}

void run_pll_tests() {
  RUN_TEST(test_pll_tracks_beyond_old_integrator_limit);
  RUN_TEST(test_pll_rejects_bad_dt);
  RUN_TEST(test_observer_locks_forward);
  RUN_TEST(test_observer_locks_reverse);
}
