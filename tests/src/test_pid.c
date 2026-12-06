/*******************************************************************************************************************************
 * @file   test_pid.c
 *
 * @brief  Source file for PID tests
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
#include <string.h>

/* Inter-component Headers */
#include "pid.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_pid.h"

static void test_pid_init(void) {
  struct PidConfig_t config = { .kp = 1.0f, .ki = 1.0f, .kd = 1.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 0.1f };

  struct PidController_t pid;

  pid_init(&pid, &config);

  TEST_ASSERT_TRUE(pid.is_initialized);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.integral);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.prev_error);
  TEST_ASSERT_FALSE(pid.has_prev_sample);
  TEST_ASSERT_EQUAL_PTR(&config, pid.config);
}

static void test_pid_invalid_config(void) {
  struct PidController_t pid;
  memset(&pid, 0xA5, sizeof(pid));
  pid_init(&pid, NULL);
  TEST_ASSERT_FALSE(pid.is_initialized);

  float output = pid_update(&pid, 10.0f, 5.0f, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, output);
}

static void test_pid_update_no_error(void) {
  struct PidConfig_t config = { .kp = 1.0f, .ki = 1.0f, .kd = 1.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 0.1f };

  struct PidController_t pid;

  pid_init(&pid, &config);

  float set_point = 10.0;
  float measurement = 10.0;
  float delta_time = 1.0;

  float output = pid_update(&pid, set_point, measurement, delta_time);

  TEST_ASSERT_EQUAL_FLOAT(0.0f, output);
}

static void test_pid_kp_update_positive_error(void) {
  struct PidConfig_t config = { .kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 0.1f };

  struct PidController_t pid;

  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 5.0f;
  float delta_time = 1.0f;

  float output = pid_update(&pid, set_point, measurement, delta_time);

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 5.0f, output);
}

static void test_pid_kp_update_negative_error(void) {
  struct PidConfig_t config = { .kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 0.1f };

  struct PidController_t pid;

  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 15.0f;
  float delta_time = 1.0f;

  float output = pid_update(&pid, set_point, measurement, delta_time);

  TEST_ASSERT_FLOAT_WITHIN(0.1f, -5.0f, output);
}

static void test_pid_ki_update_positive_error(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 1.0f, .kd = 0.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 0.1f };

  struct PidController_t pid;

  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 5.0f;
  float delta_time = 1.0f;

  float output = pid_update(&pid, set_point, measurement, delta_time);

  /* 2.5 because of trapezoidal rule for integrals */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 2.5f, output);
}

static void test_pid_ki_update_negative_error(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 1.0f, .kd = 0.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 0.1f };

  struct PidController_t pid;

  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 15.0f;
  float delta_time = 1.0f;

  float output = pid_update(&pid, set_point, measurement, delta_time);

  /* 2.5 because of trapezoidal rule for integrals */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, -2.5f, output);
}

static void test_pid_kd_update_positive_error(void) {
  struct PidConfig_t config = {
    .kp = 0.0f,
    .ki = 0.0f,
    .kd = 1.0f,
    .output_max = 100.0f,
    .output_min = -100.0f,
    .derivative_ema_alpha = 1.0f /* 1 for simpler testing. Disabling EMA */
  };

  struct PidController_t pid;
  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 5.0f;
  float delta_time = 0.1f;

  float output = pid_update(&pid, set_point, measurement, delta_time);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, output); /* First derivative is 0, there is no previous measurement yet */

  measurement = 4.0f;
  output = pid_update(&pid, set_point, measurement, delta_time);

  /* Derivative on measurement, -(4 - 5) / 0.1 = 10 */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 10.0f, output);
}

static void test_pid_kd_update_negative_error(void) {
  struct PidConfig_t config = {
    .kp = 0.0f,
    .ki = 0.0f,
    .kd = 1.0f,
    .output_max = 100.0f,
    .output_min = -100.0f,
    .derivative_ema_alpha = 1.0f /* 1 for simpler testing. Disabling EMA */
  };

  struct PidController_t pid;
  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 15.0f;
  float delta_time = 0.1f;

  float output = pid_update(&pid, set_point, measurement, delta_time);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, output); /* First derivative is 0, there is no previous measurement yet */

  measurement = 16.0f;
  output = pid_update(&pid, set_point, measurement, delta_time);

  /* Derivative on measurement, -(16 - 15) / 0.1 = -10 */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, -10.0f, output);
}

static void test_pid_kd_with_ema_filter(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 0.0f, .kd = 1.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 0.5f };

  struct PidController_t pid;
  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 5.0f;
  float delta_time = 0.1f;

  float output = pid_update(&pid, set_point, measurement, delta_time);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, output); /* First derivative is 0, there is no previous measurement yet */

  measurement = 4.0f;
  output = pid_update(&pid, set_point, measurement, delta_time);

  /* Raw derivative would be 10, but EMA filter with alpha=0.5 makes it 5 */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 5.0f, output);

  measurement = 3.0f;
  output = pid_update(&pid, set_point, measurement, delta_time);
  /* Raw derivative still 10, combined with previous filtered value gives 7.5 */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 7.5f, output);
}

static void test_pid_integral_windup_positive(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 1.0f, .kd = 0.0f, .output_max = 10.0f, .output_min = -10.0f, .derivative_ema_alpha = 1.0f };

  struct PidController_t pid;
  pid_init(&pid, &config);

  /* Large error to trigger windup */
  float set_point = 20.0f;
  float measurement = 0.0f;
  float delta_time = 1.0f;

  /* Run multiple times to build up the integral */
  for (int i = 0; i < 5; i++) {
    float output = pid_update(&pid, set_point, measurement, delta_time);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 10.0f, output); /* Should remain at max */
  }
}

static void test_pid_integral_windup_negative(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 1.0f, .kd = 0.0f, .output_max = 10.0f, .output_min = -10.0f, .derivative_ema_alpha = 1.0f };

  struct PidController_t pid;
  pid_init(&pid, &config);

  /* Large error to trigger windup */
  float set_point = -20.0f;
  float measurement = 0.0f;
  float delta_time = 1.0f;

  /* Run multiple times to build up the integral */
  for (int i = 0; i < 5; i++) {
    float output = pid_update(&pid, set_point, measurement, delta_time);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -10.0f, output); /* Should remain at min */
  }
}

static void test_pid_zero_delta_time(void) {
  struct PidConfig_t config = { .kp = 1.0f, .ki = 1.0f, .kd = 1.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 1.0f };

  struct PidController_t pid;
  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 5.0f;
  float delta_time = 0.0f;

  float output = pid_update(&pid, set_point, measurement, delta_time);

  /* Should only include proportional term since dt=0 */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 5.0f, output);
}

static void test_pid_large_delta_time(void) {
  struct PidConfig_t config = { .kp = 1.0f, .ki = 1.0f, .kd = 1.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 1.0f };

  struct PidController_t pid;
  pid_init(&pid, &config);

  float set_point = 10.0f;
  float measurement = 5.0f;
  float delta_time = 100.0f;

  float output = pid_update(&pid, set_point, measurement, delta_time);

  /* Should handle large dt gracefully without exploding */
  TEST_ASSERT_TRUE(output <= pid.config->output_max);
  TEST_ASSERT_TRUE(output >= pid.config->output_min);
}

static void test_pid_changing_setpoint(void) {
  struct PidConfig_t config = { .kp = 1.0f, .ki = 0.1f, .kd = 0.1f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 1.0f };

  struct PidController_t pid;
  pid_init(&pid, &config);

  float measurement = 0.0f;
  float delta_time = 0.1f;

  /* First setpoint */
  float output = pid_update(&pid, 10.0f, measurement, delta_time);
  float first_output = output;

  /* Change setpoint */
  output = pid_update(&pid, 20.0f, measurement, delta_time);

  /* Output should be larger due to larger error */
  TEST_ASSERT_TRUE(output > first_output);
}

static void test_pid_saturation_without_ki(void) {
  /* The old anti-windup divided by ki, so a saturated P-only loop produced NaN */
  struct PidConfig_t config = { .kp = 10.0f, .ki = 0.0f, .kd = 0.0f, .output_max = 1.0f, .output_min = -1.0f, .derivative_ema_alpha = 1.0f };
  struct PidController_t pid;
  pid_init(&pid, &config);

  float output = pid_update(&pid, 10.0f, 0.0f, 0.001f);
  TEST_ASSERT_FALSE(isnan(output));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, output);
  TEST_ASSERT_FALSE(isnan(pid.integral));
}

static void test_pid_windup_recovery(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 1.0f, .kd = 0.0f, .output_max = 10.0f, .output_min = -10.0f, .derivative_ema_alpha = 1.0f };
  struct PidController_t pid;
  pid_init(&pid, &config);

  /* Hold a big error for a long time while saturated */
  for (int i = 0; i < 100; i++) {
    pid_update(&pid, 100.0f, 0.0f, 1.0f);
  }
  TEST_ASSERT_TRUE(pid.integral <= config.output_max + 1e-3f);

  /* Once the error flips the output must leave saturation right away, not after unwinding 100 steps */
  float output = 0.0f;
  for (int i = 0; i < 3; i++) {
    output = pid_update(&pid, -10.0f, 0.0f, 1.0f);
  }
  TEST_ASSERT_TRUE(output < config.output_max);
}

static void test_pid_no_derivative_kick_on_setpoint_step(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 0.0f, .kd = 1.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 1.0f };
  struct PidController_t pid;
  pid_init(&pid, &config);

  pid_update(&pid, 0.0f, 5.0f, 0.1f);

  /* Setpoint jumps but the measurement holds, derivative on measurement stays 0 */
  float output = pid_update(&pid, 50.0f, 5.0f, 0.1f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, output);
}

static void test_pid_derivative_runs_on_zero_crossing_error(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 0.0f, .kd = 1.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 1.0f };
  struct PidController_t pid;
  pid_init(&pid, &config);

  /* First error is exactly 0, the old code then skipped the derivative on the next update */
  pid_update(&pid, 10.0f, 10.0f, 0.1f);
  float output = pid_update(&pid, 10.0f, 9.0f, 0.1f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, output);
}

/* First order plant τ dx/dt = -x + u, a PI loop must settle on the setpoint with no steady state error */
static void test_pid_closed_loop_settles(void) {
  struct PidConfig_t config = { .kp = 2.0f, .ki = 40.0f, .kd = 0.0f, .output_max = 10.0f, .output_min = -10.0f, .derivative_ema_alpha = 1.0f };
  struct PidController_t pid;
  pid_init(&pid, &config);

  const float dt = 0.001f;
  const float tau = 0.05f;
  float x = 0.0f;
  float peak = 0.0f;
  for (int i = 0; i < 2000; i++) {
    float u = pid_update(&pid, 1.0f, x, dt);
    x += (dt / tau) * (u - x);
    peak = fmaxf(peak, x);
  }

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, x);
  TEST_ASSERT_TRUE(peak < 1.5f);
}

static void test_pid_reset_clears_history(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 1.0f, .kd = 1.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 1.0f };
  struct PidController_t pid;
  pid_init(&pid, &config);

  pid_update(&pid, 10.0f, 0.0f, 0.1f);
  pid_update(&pid, 10.0f, 2.0f, 0.1f);
  TEST_ASSERT_TRUE(pid.integral != 0.0f);

  pid_reset(&pid);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.integral);
  TEST_ASSERT_FALSE(pid.has_prev_sample);
  TEST_ASSERT_TRUE(pid.is_initialized);
  TEST_ASSERT_EQUAL_PTR(&config, pid.config);

  /* No derivative spike from the measurement before the reset */
  float output = pid_update(&pid, 0.0f, 50.0f, 0.1f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.5f, output);
}

static void test_pid_output_clamped_both_sides(void) {
  struct PidConfig_t config = { .kp = 100.0f, .ki = 0.0f, .kd = 0.0f, .output_max = 3.0f, .output_min = -2.0f, .derivative_ema_alpha = 1.0f };
  struct PidController_t pid;
  pid_init(&pid, &config);

  TEST_ASSERT_EQUAL_FLOAT(3.0f, pid_update(&pid, 10.0f, 0.0f, 0.1f));
  TEST_ASSERT_EQUAL_FLOAT(-2.0f, pid_update(&pid, -10.0f, 0.0f, 0.1f));
}

static void test_pid_integral_holds_with_zero_error(void) {
  struct PidConfig_t config = { .kp = 0.0f, .ki = 1.0f, .kd = 0.0f, .output_max = 100.0f, .output_min = -100.0f, .derivative_ema_alpha = 1.0f };
  struct PidController_t pid;
  pid_init(&pid, &config);

  pid_update(&pid, 4.0f, 0.0f, 1.0f); /* 0.5 * (4 + 0) = 2 */
  pid_update(&pid, 0.0f, 0.0f, 1.0f); /* 0.5 * (0 + 4) = 2, so 4 */

  /* Once the error stays 0 the integral holds its value, it does not leak */
  for (int i = 0; i < 10; i++) {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f, pid_update(&pid, 0.0f, 0.0f, 1.0f));
  }
}

static void test_pid_null_safe(void) {
  struct PidConfig_t config = { .kp = 1.0f };
  pid_init(NULL, &config);
  pid_reset(NULL);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_update(NULL, 1.0f, 0.0f, 0.1f));
}

void run_pid_tests(void) {
  RUN_TEST(test_pid_init);
  RUN_TEST(test_pid_invalid_config);
  RUN_TEST(test_pid_update_no_error);
  RUN_TEST(test_pid_kp_update_positive_error);
  RUN_TEST(test_pid_kp_update_negative_error);
  RUN_TEST(test_pid_ki_update_positive_error);
  RUN_TEST(test_pid_ki_update_negative_error);
  RUN_TEST(test_pid_kd_update_positive_error);
  RUN_TEST(test_pid_kd_update_negative_error);
  RUN_TEST(test_pid_kd_with_ema_filter);
  RUN_TEST(test_pid_integral_windup_positive);
  RUN_TEST(test_pid_integral_windup_negative);
  RUN_TEST(test_pid_zero_delta_time);
  RUN_TEST(test_pid_large_delta_time);
  RUN_TEST(test_pid_changing_setpoint);
  RUN_TEST(test_pid_saturation_without_ki);
  RUN_TEST(test_pid_windup_recovery);
  RUN_TEST(test_pid_no_derivative_kick_on_setpoint_step);
  RUN_TEST(test_pid_derivative_runs_on_zero_crossing_error);
  RUN_TEST(test_pid_closed_loop_settles);
  RUN_TEST(test_pid_reset_clears_history);
  RUN_TEST(test_pid_output_clamped_both_sides);
  RUN_TEST(test_pid_integral_holds_with_zero_error);
  RUN_TEST(test_pid_null_safe);
}
