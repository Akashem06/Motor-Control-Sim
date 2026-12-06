/*******************************************************************************************************************************
 * @file   test_motor.c
 *
 * @brief  Source file for the generic motor object tests (motor_run, limits, timing)
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <string.h>

/* Inter-component Headers */
#include "motor.h"
#include "unity.h"

/* Intra-component Headers */
#include "hal_mock.h"
#include "test_helpers.h"
#include "test_motor.h"

#define MAX_RECORDED_CALLS 8U /**< Calls the fake driver remembers */

/* Fake driver stage, records the call order and fails on request */
typedef enum {
  STAGE_UPDATE_STATE,
  STAGE_COMMUTATE,
  STAGE_UPDATE_PWM,
} FakeStage_t;

static struct MotorConfig_t s_config;
static struct Motor_t s_motor;
static FakeStage_t s_calls[MAX_RECORDED_CALLS];
static uint32_t s_num_calls;
static int s_fail_stage;
static MotorError_t s_fail_error;

static MotorError_t fake_stage(FakeStage_t stage) {
  if (s_num_calls < MAX_RECORDED_CALLS) {
    s_calls[s_num_calls] = stage;
  }
  s_num_calls++;
  return ((int)stage == s_fail_stage) ? s_fail_error : MOTOR_OK;
}

static MotorError_t fake_update_state(struct Motor_t *motor) {
  (void)motor;
  return fake_stage(STAGE_UPDATE_STATE);
}

static MotorError_t fake_commutate(struct Motor_t *motor) {
  (void)motor;
  return fake_stage(STAGE_COMMUTATE);
}

static MotorError_t fake_update_pwm(struct Motor_t *motor) {
  (void)motor;
  return fake_stage(STAGE_UPDATE_PWM);
}

static void reset_motor(void) {
  test_config_defaults(&s_config);
  s_config.max_current = 10.0f;
  s_config.max_voltage = 24.0f;
  memset(&s_motor, 0, sizeof(s_motor));
  s_motor.config = &s_config;
  s_motor.state.dc_voltage = 24.0f;

  s_motor.driver.update_state = fake_update_state;
  s_motor.driver.commutate = fake_commutate;
  s_motor.driver.update_pwm = fake_update_pwm;
  s_num_calls = 0U;
  s_fail_stage = -1;
  s_fail_error = MOTOR_OK;
}

static void test_motor_run_calls_stages_in_order(void) {
  reset_motor();
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));
  TEST_ASSERT_EQUAL_UINT32(3U, s_num_calls);
  TEST_ASSERT_EQUAL(STAGE_UPDATE_STATE, s_calls[0]);
  TEST_ASSERT_EQUAL(STAGE_COMMUTATE, s_calls[1]);
  TEST_ASSERT_EQUAL(STAGE_UPDATE_PWM, s_calls[2]);
}

static void test_motor_run_stops_at_update_state_error(void) {
  reset_motor();
  s_fail_stage = STAGE_UPDATE_STATE;
  s_fail_error = MOTOR_OVERCURRENT_ERROR;
  TEST_ASSERT_EQUAL(MOTOR_OVERCURRENT_ERROR, motor_run(&s_motor));
  TEST_ASSERT_EQUAL_UINT32(1U, s_num_calls);
}

static void test_motor_run_stops_at_commutate_error(void) {
  reset_motor();
  s_fail_stage = STAGE_COMMUTATE;
  s_fail_error = MOTOR_STALL_ERROR;
  TEST_ASSERT_EQUAL(MOTOR_STALL_ERROR, motor_run(&s_motor));
  TEST_ASSERT_EQUAL_UINT32(2U, s_num_calls);
}

static void test_motor_run_reports_update_pwm_error(void) {
  reset_motor();
  s_fail_stage = STAGE_UPDATE_PWM;
  s_fail_error = MOTOR_INTERNAL_ERROR;
  TEST_ASSERT_EQUAL(MOTOR_INTERNAL_ERROR, motor_run(&s_motor));
  TEST_ASSERT_EQUAL_UINT32(3U, s_num_calls);
}

static void test_motor_run_null(void) {
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor_run(NULL));
}

static void test_limits_negative_overcurrent(void) {
  reset_motor();
  s_motor.state.phase_currents[MOTOR_PHASE_C] = -12.0f;
  TEST_ASSERT_EQUAL(MOTOR_OVERCURRENT_ERROR, motor_check_limits(&s_motor));
}

static void test_limits_bus_overvoltage(void) {
  reset_motor();
  s_motor.state.dc_voltage = 30.0f;
  TEST_ASSERT_EQUAL(MOTOR_OVERVOLTAGE_ERROR, motor_check_limits(&s_motor));
}

static void test_limits_phase_voltage_ignored(void) {
  /* Terminal voltages swing with the PWM, only the bus is an overvoltage */
  reset_motor();
  s_motor.state.phase_voltages[MOTOR_PHASE_A] = 30.0f;
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_check_limits(&s_motor));
}

static void test_limits_ok(void) {
  reset_motor();
  s_motor.state.phase_currents[MOTOR_PHASE_A] = 5.0f;
  s_motor.state.phase_currents[MOTOR_PHASE_B] = -5.0f;
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_check_limits(&s_motor));
}

static void test_limits_exactly_at_limit_ok(void) {
  reset_motor();
  s_motor.state.dc_voltage = s_config.max_voltage;
  s_motor.state.phase_currents[MOTOR_PHASE_A] = s_config.max_current;
  s_motor.state.phase_currents[MOTOR_PHASE_B] = -s_config.max_current;
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_check_limits(&s_motor));
}

static void test_limits_null(void) {
  reset_motor();
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor_check_limits(NULL));
  s_motor.config = NULL;
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor_check_limits(&s_motor));
}

static void test_delta_time(void) {
  reset_motor();
  s_motor.state.last_update_time = 1000U;
  hal_mock_set_test_micros(3000U);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_EXACT, 0.002f, motor_update_delta_time(&s_motor));
  TEST_ASSERT_EQUAL_UINT32(3000U, s_motor.state.last_update_time);

  /* Same timestamp again is a zero step, not a negative one */
  TEST_ASSERT_EQUAL_FLOAT(0.0f, motor_update_delta_time(&s_motor));
}

static void test_delta_time_rollover(void) {
  /* The 32-bit microsecond counter wraps after ~71 minutes */
  reset_motor();
  s_motor.state.last_update_time = 0xFFFFFF00U;
  hal_mock_set_test_micros(0x00000100U);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_EXACT, 512e-6f, motor_update_delta_time(&s_motor));
}

void run_motor_tests(void) {
  RUN_TEST(test_motor_run_calls_stages_in_order);
  RUN_TEST(test_motor_run_stops_at_update_state_error);
  RUN_TEST(test_motor_run_stops_at_commutate_error);
  RUN_TEST(test_motor_run_reports_update_pwm_error);
  RUN_TEST(test_motor_run_null);
  RUN_TEST(test_limits_negative_overcurrent);
  RUN_TEST(test_limits_bus_overvoltage);
  RUN_TEST(test_limits_phase_voltage_ignored);
  RUN_TEST(test_limits_ok);
  RUN_TEST(test_limits_exactly_at_limit_ok);
  RUN_TEST(test_limits_null);
  RUN_TEST(test_delta_time);
  RUN_TEST(test_delta_time_rollover);
}
