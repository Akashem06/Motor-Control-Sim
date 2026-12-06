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

/* Bring up a running sensored motor at hall state 011 (step 0 forward) */
static struct BLDC6StepSensoredData_t *init_running_motor(struct Motor_t *motor, struct MotorConfig_t *config) {
  memset(motor, 0, sizeof(*motor));
  memset(config, 0, sizeof(*config));
  config->pole_pairs = 2;
  config->max_current = 20.0f;
  config->max_voltage = 24.0f;
  config->max_velocity = 1000.0f;
  config->control_mode = CONTROL_MODE_VOLTAGE;

  hal_mock_set_test_hall_state(0b011U);
  bldc_6step_sensored_create_driver(motor);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor->driver.init(motor, config));

  struct BLDC6StepSensoredData_t *bldc = (struct BLDC6StepSensoredData_t *)motor->private_data;
  TEST_ASSERT_EQUAL(MOTOR_MODE_RUNNING, bldc->mode);
  TEST_ASSERT_EQUAL(0U, bldc->step);
  return bldc;
}

void test_bldc_sensored_commutates_through_motor_run() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensoredData_t *bldc = init_running_motor(&motor, &config);

  /* Regression, update_state used to consume the hall edge so commutate never saw it */
  hal_mock_set_test_hall_state(0b001U);
  hal_mock_set_test_micros(hal_get_micros() + 1000U);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&motor));
  TEST_ASSERT_EQUAL(1U, bldc->step);
}

void test_bldc_sensored_speed_from_hall_period() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensoredData_t *bldc = init_running_motor(&motor, &config);

  /* 60 electrical degrees in 1ms with 2 pole pairs is (π/3) / 0.001 / 2 = 523.6 rad/s mechanical */
  hal_mock_set_test_hall_state(0b001U);
  hal_mock_set_test_micros(bldc->last_commutation_time + 1000U);
  motor.driver.commutate(&motor);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 523.6f, bldc->estimated_speed);
}

void test_bldc_sensored_reverse_is_opposite_vector() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensoredData_t *bldc = init_running_motor(&motor, &config);

  /* Reverse torque at the same hall state is 180 electrical degrees (3 steps) from forward */
  bldc->direction = false;
  hal_mock_set_test_hall_state(0b001U);
  motor.driver.commutate(&motor);
  TEST_ASSERT_EQUAL((1U + 3U) % 6U, bldc->step);
}

void test_bldc_sensored_invalid_hall_state() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensoredData_t *bldc = init_running_motor(&motor, &config);

  hal_mock_set_test_hall_state(0b111U);
  TEST_ASSERT_EQUAL(MOTOR_HAL_ERROR, motor.driver.commutate(&motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, bldc->mode);
}

void test_bldc_sensored_voltage_mode_duty() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensoredData_t *bldc = init_running_motor(&motor, &config);

  /* 12V on a 24V bus is 50% duty */
  motor.driver.set_voltage(&motor, 12.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&motor));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, bldc->pwm_duty);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, hal_mock_get_test_pwm_duty_cycles()[MOTOR_PHASE_A]);
}

void run_bldc_sensored_driver_tests() {
  RUN_TEST(test_bldc_sensored_commutates_through_motor_run);
  RUN_TEST(test_bldc_sensored_speed_from_hall_period);
  RUN_TEST(test_bldc_sensored_reverse_is_opposite_vector);
  RUN_TEST(test_bldc_sensored_invalid_hall_state);
  RUN_TEST(test_bldc_sensored_voltage_mode_duty);
}
