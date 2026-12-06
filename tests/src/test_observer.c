/*******************************************************************************************************************************
 * @file   test_observer.c
 *
 * @brief  Source file for the back-EMF PLL observer tests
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
#include "unity.h"

/* Intra-component Headers */
#include "test_helpers.h"
#include "test_observer.h"

#define TEST_DT 0.0001f           /**< 10kHz control loop (s) */
#define TEST_STEPS 3000U          /**< 0.3s of simulated time */
#define TEST_FLUX_LINKAGE 0.01f   /**< Magnet flux linkage (Wb) */
#define TEST_RS 0.5f              /**< Stator resistance (Ohm) */
#define TEST_LS 0.0005f           /**< Stator inductance (H) */
#define TEST_START_ANGLE 1.0f     /**< True rotor angle at t = 0, the observer starts at 0 (rad) */

static const struct BackEMFPLLConfig_t s_config = {
  .pll_cfg = { .kp = 200.0f, .ki = 10000.0f, .max_omega = 2000.0f, .filter_alpha = 0.0f, .enable_filtering = false },
  .Rs = TEST_RS,
  .Ls = TEST_LS,
  .lambda_pm = TEST_FLUX_LINKAGE,
};

static void start_observer(struct FOCObserver_t *observer) {
  memset(observer, 0, sizeof(*observer));
  TEST_ASSERT_EQUAL(MOTOR_OK, foc_observer_backemf_pll_create_driver(observer, &s_config));
  TEST_ASSERT_EQUAL(MOTOR_OK, observer->driver.init(observer));
}

/*
 * Drive the observer with an ideal PMSM, e = ω*λ*[-sin(θ), cos(θ)], carrying iq_amps of q-axis current
 * The terminal voltage adds the Rs*i and Ls*di/dt drops the observer has to remove. Returns the final true angle
 */
static float run_motor(struct FOCObserver_t *observer, float omega, float iq_amps, float *theta_est, float *omega_est) {
  float theta = TEST_START_ANGLE;
  for (uint32_t i = 0U; i < TEST_STEPS; i++) {
    theta = normalize_angle(theta + (omega * TEST_DT));
    float s = sinf(theta);
    float c = cosf(theta);

    float i_alpha = -iq_amps * s;
    float i_beta = iq_amps * c;
    float di_alpha = -iq_amps * omega * c;
    float di_beta = -iq_amps * omega * s;

    float v_alpha = (-omega * TEST_FLUX_LINKAGE * s) + (TEST_RS * i_alpha) + (TEST_LS * di_alpha);
    float v_beta = (omega * TEST_FLUX_LINKAGE * c) + (TEST_RS * i_beta) + (TEST_LS * di_beta);
    TEST_ASSERT_EQUAL(MOTOR_OK, observer->driver.update(observer, v_alpha, v_beta, i_alpha, i_beta, TEST_DT, theta_est, omega_est));
  }
  return theta;
}

static void assert_locked(float omega, float iq_amps) {
  struct FOCObserver_t observer;
  start_observer(&observer);

  float theta_est, omega_est;
  float theta = run_motor(&observer, omega, iq_amps, &theta_est, &omega_est);

  TEST_ASSERT_FLOAT_WITHIN(0.02f * fabsf(omega), omega, omega_est);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, wrap_angle_pm_pi(theta - theta_est));
}

static void test_observer_locks_forward(void) {
  assert_locked(300.0f, 0.0f);
}

static void test_observer_locks_reverse(void) {
  assert_locked(-300.0f, 0.0f);
}

static void test_observer_locks_under_load(void) {
  /* 5A of torque current puts 2.5V of Rs drop on the terminals, more than the 3V BEMF itself */
  assert_locked(300.0f, 5.0f);
}

static void test_observer_bemf_magnitude(void) {
  struct FOCObserver_t observer;
  start_observer(&observer);

  float theta_est, omega_est;
  run_motor(&observer, 300.0f, 5.0f, &theta_est, &omega_est);

  float e_alpha, e_beta, e_mag;
  TEST_ASSERT_EQUAL(MOTOR_OK, foc_observer_backemf_pll_get_bemf(&observer, &e_alpha, &e_beta, &e_mag));

  /* Backward difference di/dt lags half a sample, about 11mV here from the 0.75V inductive drop */
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 300.0f * TEST_FLUX_LINKAGE, e_mag);
}

static void test_observer_status(void) {
  struct FOCObserver_t observer;
  start_observer(&observer);

  float theta_est, omega_est;
  run_motor(&observer, 300.0f, 0.0f, &theta_est, &omega_est);

  bool converged = false;
  uint32_t count = 0U;
  float max_error = 0.0f;
  TEST_ASSERT_EQUAL(MOTOR_OK, foc_observer_backemf_pll_get_status(&observer, &converged, &count, &max_error));
  TEST_ASSERT_TRUE(converged);
  TEST_ASSERT_EQUAL_UINT32(TEST_STEPS, count);
  TEST_ASSERT_TRUE(max_error > 0.0f);
}

static void test_observer_reset(void) {
  struct FOCObserver_t observer;
  start_observer(&observer);

  float theta_est, omega_est;
  run_motor(&observer, 300.0f, 0.0f, &theta_est, &omega_est);
  TEST_ASSERT_EQUAL(MOTOR_OK, observer.driver.reset(&observer));

  bool converged = true;
  uint32_t count = 1U;
  float max_error = 1.0f;
  foc_observer_backemf_pll_get_status(&observer, &converged, &count, &max_error);
  TEST_ASSERT_EQUAL_UINT32(0U, count);
  TEST_ASSERT_FALSE(converged);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, observer.estimated_theta);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, observer.estimated_omega);
}

static void test_observer_coasts_without_bemf(void) {
  struct FOCObserver_t observer;
  start_observer(&observer);

  /* At standstill there is no BEMF to lock to, the estimate holds instead of chasing noise */
  float theta_est = 1.0f, omega_est = 1.0f;
  for (uint32_t i = 0U; i < 100U; i++) {
    TEST_ASSERT_EQUAL(MOTOR_OK, observer.driver.update(&observer, 0.0f, 0.0f, 0.0f, 0.0f, TEST_DT, &theta_est, &omega_est));
  }
  TEST_ASSERT_EQUAL_FLOAT(0.0f, theta_est);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, omega_est);
}

static void test_observer_rejects_bad_args(void) {
  struct FOCObserver_t observer;
  float theta, omega;
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, foc_observer_backemf_pll_create_driver(NULL, &s_config));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, foc_observer_backemf_pll_create_driver(&observer, NULL));

  start_observer(&observer);
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, observer.driver.update(&observer, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, &theta, &omega));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, observer.driver.update(&observer, 1.0f, 0.0f, 0.0f, 0.0f, TEST_DT, NULL, &omega));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, observer.driver.update(NULL, 1.0f, 0.0f, 0.0f, 0.0f, TEST_DT, &theta, &omega));
}

static void test_observer_update_before_init(void) {
  struct FOCObserver_t observer;
  memset(&observer, 0, sizeof(observer));
  foc_observer_backemf_pll_create_driver(&observer, &s_config);

  float theta, omega, e_alpha, e_beta, e_mag;
  TEST_ASSERT_EQUAL(MOTOR_UNINITIALIZED, observer.driver.update(&observer, 1.0f, 0.0f, 0.0f, 0.0f, TEST_DT, &theta, &omega));
  TEST_ASSERT_EQUAL(MOTOR_UNINITIALIZED, foc_observer_backemf_pll_get_bemf(&observer, &e_alpha, &e_beta, &e_mag));
}

void run_observer_tests(void) {
  RUN_TEST(test_observer_locks_forward);
  RUN_TEST(test_observer_locks_reverse);
  RUN_TEST(test_observer_locks_under_load);
  RUN_TEST(test_observer_bemf_magnitude);
  RUN_TEST(test_observer_status);
  RUN_TEST(test_observer_reset);
  RUN_TEST(test_observer_coasts_without_bemf);
  RUN_TEST(test_observer_rejects_bad_args);
  RUN_TEST(test_observer_update_before_init);
}
