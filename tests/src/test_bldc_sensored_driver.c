/*******************************************************************************************************************************
 * @file   test_bldc_sensored_driver.c
 *
 * @brief  Source file for the sensored BLDC driver tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Inter-component Headers */
#include "bldc_6step_sensored.h"
#include "hal.h"
#include "motor.h"
#include "unity.h"

/* Intra-component Headers */
#include "hal_mock.h"
#include "test_bldc_sensored_driver.h"
#include "test_helpers.h"

#define STEP_PERIOD_US 1000U /**< Time between hall edges in the sequence tests (us) */

/* Hall codes in forward rotation order, index is the forward step */
static const uint8_t s_forward_halls[NUM_COMMUTATION_STEPS] = { 0b011U, 0b001U, 0b101U, 0b100U, 0b110U, 0b010U };

static struct MotorConfig_t s_config;
static struct Motor_t s_motor;

/* Running sensored motor, 2 pole pairs, voltage mode, halls at 011 (forward step 0) */
static struct BLDC6StepSensoredData_t *start_motor(void) {
  test_config_defaults(&s_config);
  s_config.pole_pairs = 2U;
  struct BLDC6StepSensoredData_t *bldc = test_start_sensored(&s_motor, &s_config, s_forward_halls[0]);
  TEST_ASSERT_EQUAL_UINT8(0U, bldc->step);
  return bldc;
}

/* Present a hall edge STEP_PERIOD_US after the last one and commutate */
static MotorError_t hall_edge(struct BLDC6StepSensoredData_t *bldc, uint8_t hall_state) {
  hal_mock_set_test_hall_state(hall_state);
  hal_mock_set_test_micros(bldc->last_commutation_time + STEP_PERIOD_US);
  return s_motor.driver.commutate(&s_motor);
}

static void test_bldc_sensored_commutates_through_motor_run(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();

  /* Regression, update_state used to consume the hall edge so commutate never saw it */
  hal_mock_set_test_hall_state(s_forward_halls[1]);
  hal_mock_set_test_micros(hal_get_micros() + 1000U);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));
  TEST_ASSERT_EQUAL_UINT8(1U, bldc->step);
}

static void test_bldc_sensored_speed_from_hall_period(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();

  /* 60 electrical degrees in 1ms with 2 pole pairs is (π/3) / 0.001 / 2 = 523.6 rad/s mechanical */
  TEST_ASSERT_EQUAL(MOTOR_OK, hall_edge(bldc, s_forward_halls[1]));
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 523.6f, bldc->estimated_speed);
  TEST_ASSERT_EQUAL_UINT32(STEP_PERIOD_US, bldc->commutation_period);
}

static void test_bldc_sensored_full_forward_revolution(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();

  /* Walk the halls through one electrical revolution, every edge moves exactly one step forward */
  for (uint8_t i = 1U; i <= NUM_COMMUTATION_STEPS; i++) {
    uint8_t expected = (uint8_t)(i % NUM_COMMUTATION_STEPS);
    TEST_ASSERT_EQUAL(MOTOR_OK, hall_edge(bldc, s_forward_halls[expected]));
    TEST_ASSERT_EQUAL_UINT8(expected, bldc->step);
    TEST_ASSERT_TRUE(bldc->estimated_speed > 0.0f);
  }
}

static void test_bldc_sensored_full_reverse_revolution(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();
  bldc->direction = false;

  /* Rotor turning backwards, halls run in reverse and every step is the opposite vector of forward */
  for (uint8_t i = 1U; i <= NUM_COMMUTATION_STEPS; i++) {
    uint8_t fwd = (uint8_t)((NUM_COMMUTATION_STEPS - i) % NUM_COMMUTATION_STEPS);
    TEST_ASSERT_EQUAL(MOTOR_OK, hall_edge(bldc, s_forward_halls[fwd]));
    TEST_ASSERT_EQUAL_UINT8((fwd + 3U) % NUM_COMMUTATION_STEPS, bldc->step);
    TEST_ASSERT_TRUE(bldc->estimated_speed < 0.0f);
  }
}

static void test_bldc_sensored_reverse_is_opposite_vector(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();

  /* Reverse torque at the same hall state is 180 electrical degrees (3 steps) from forward */
  bldc->direction = false;
  hal_mock_set_test_hall_state(s_forward_halls[1]);
  s_motor.driver.commutate(&s_motor);
  TEST_ASSERT_EQUAL_UINT8((1U + 3U) % 6U, bldc->step);
}

static void test_bldc_sensored_no_edge_no_commutation(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();
  uint32_t last = bldc->last_commutation_time;

  hal_mock_set_test_micros(last + 500U);
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_EQUAL_UINT8(0U, bldc->step);
  TEST_ASSERT_EQUAL_UINT32(last, bldc->last_commutation_time);
}

static void test_bldc_sensored_commutation_drives_new_step(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();
  bldc->pwm_duty = 0.3f;

  /* Step 1 is A high, C low, B floating */
  hall_edge(bldc, s_forward_halls[1]);
  uint8_t *states = hal_mock_get_test_gpio_states();
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_PWM, states[MOTOR_PHASE_A]);
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, states[MOTOR_PHASE_B]);
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_LOW, states[MOTOR_PHASE_C]);
  TEST_ASSERT_EQUAL_FLOAT(0.3f, hal_mock_get_test_pwm_duty_cycles()[MOTOR_PHASE_A]);
}

static void test_bldc_sensored_invalid_hall_state(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();

  hal_mock_set_test_hall_state(0b111U);
  TEST_ASSERT_EQUAL(MOTOR_HAL_ERROR, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, bldc->mode);
}

static void test_bldc_sensored_disconnected_halls(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();

  hal_mock_set_test_hall_state(0b000U);
  TEST_ASSERT_EQUAL(MOTOR_HAL_ERROR, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, bldc->mode);
}

static void test_bldc_sensored_init_rejects_bad_halls(void) {
  test_config_defaults(&s_config);
  memset(&s_motor, 0, sizeof(s_motor));
  bldc_6step_sensored_create_driver(&s_motor);
  hal_mock_set_test_hall_state(0b111U);

  TEST_ASSERT_EQUAL(MOTOR_INIT_ERROR, s_motor.driver.init(&s_motor, &s_config));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, ((struct BLDC6StepSensoredData_t *)s_motor.private_data)->mode);
}

static void test_bldc_sensored_init_hal_failure(void) {
  test_config_defaults(&s_config);
  memset(&s_motor, 0, sizeof(s_motor));
  bldc_6step_sensored_create_driver(&s_motor);
  hal_mock_set_init_result(false);

  TEST_ASSERT_EQUAL(MOTOR_INIT_ERROR, s_motor.driver.init(&s_motor, &s_config));
  TEST_ASSERT_FALSE(s_motor.state.is_initialized);
}

static void test_bldc_sensored_init_starts_outputs_off(void) {
  start_motor();
  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, hal_mock_get_test_gpio_states()[phase]);
  }
}

static void test_bldc_sensored_speed_times_out(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();
  hall_edge(bldc, s_forward_halls[1]);
  TEST_ASSERT_TRUE(bldc->estimated_speed > 0.0f);

  /* No edge for longer than SPEED_TIMEOUT_US, the rotor stopped and the speed must read 0 */
  hal_mock_set_test_micros(bldc->last_commutation_time + SPEED_TIMEOUT_US + 1U);
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.update_state(&s_motor));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, bldc->estimated_speed);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, s_motor.state.velocity);
}

static void test_bldc_sensored_voltage_mode_duty(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();

  /* 12V on a 24V bus is 50% duty */
  s_motor.driver.set_voltage(&s_motor, 12.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, bldc->pwm_duty);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, hal_mock_get_test_pwm_duty_cycles()[MOTOR_PHASE_A]);
}

static void test_bldc_sensored_current_loop_direction(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();
  s_config.current_pid_config = test_pid_p_only(0.1f, -1.0f, 1.0f);
  s_motor.driver.set_current(&s_motor, 5.0f);

  /* Below the setpoint the duty rises, step 0 conducts A to B */
  hal_mock_set_test_phase_current(MOTOR_PHASE_A, 1.0f);
  hal_mock_set_test_phase_current(MOTOR_PHASE_B, -1.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.update_state(&s_motor));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.4f, bldc->pwm_duty);

  /* Above the setpoint it backs off */
  hal_mock_set_test_phase_current(MOTOR_PHASE_A, 8.0f);
  hal_mock_set_test_phase_current(MOTOR_PHASE_B, -8.0f);
  s_motor.driver.update_state(&s_motor);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, bldc->pwm_duty);
}

static void test_bldc_sensored_fault_latches_outputs_off(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();
  s_motor.driver.set_voltage(&s_motor, 12.0f);

  hal_mock_set_test_phase_current(MOTOR_PHASE_A, 30.0f);
  TEST_ASSERT_EQUAL(MOTOR_OVERCURRENT_ERROR, motor_run(&s_motor));

  /* The fault clears but the driver stays down until it is initialized again */
  hal_mock_set_test_phase_current(MOTOR_PHASE_A, 0.0f);
  hal_mock_set_test_hall_state(s_forward_halls[1]);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, bldc->mode);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, bldc->pwm_duty);
  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, hal_mock_get_test_gpio_states()[phase]);
  }
}

static void test_bldc_sensored_deinit(void) {
  struct BLDC6StepSensoredData_t *bldc = start_motor();
  s_motor.driver.set_voltage(&s_motor, 12.0f);
  motor_run(&s_motor);

  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.deinit(&s_motor));
  TEST_ASSERT_FALSE(s_motor.state.is_initialized);
  TEST_ASSERT_EQUAL(MOTOR_MODE_STOPPED, bldc->mode);
  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, hal_mock_get_test_gpio_states()[phase]);
  }
}

static void test_bldc_sensored_null_args(void) {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));
  bldc_6step_sensored_create_driver(&motor);
  test_config_defaults(&s_config);

  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.init(NULL, &s_config));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.init(&motor, NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.deinit(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.update_state(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.commutate(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.update_pwm(NULL));
}

void run_bldc_sensored_driver_tests(void) {
  RUN_TEST(test_bldc_sensored_commutates_through_motor_run);
  RUN_TEST(test_bldc_sensored_speed_from_hall_period);
  RUN_TEST(test_bldc_sensored_full_forward_revolution);
  RUN_TEST(test_bldc_sensored_full_reverse_revolution);
  RUN_TEST(test_bldc_sensored_reverse_is_opposite_vector);
  RUN_TEST(test_bldc_sensored_no_edge_no_commutation);
  RUN_TEST(test_bldc_sensored_commutation_drives_new_step);
  RUN_TEST(test_bldc_sensored_invalid_hall_state);
  RUN_TEST(test_bldc_sensored_disconnected_halls);
  RUN_TEST(test_bldc_sensored_init_rejects_bad_halls);
  RUN_TEST(test_bldc_sensored_init_hal_failure);
  RUN_TEST(test_bldc_sensored_init_starts_outputs_off);
  RUN_TEST(test_bldc_sensored_speed_times_out);
  RUN_TEST(test_bldc_sensored_voltage_mode_duty);
  RUN_TEST(test_bldc_sensored_current_loop_direction);
  RUN_TEST(test_bldc_sensored_fault_latches_outputs_off);
  RUN_TEST(test_bldc_sensored_deinit);
  RUN_TEST(test_bldc_sensored_null_args);
}
