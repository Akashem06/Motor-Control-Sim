/*******************************************************************************************************************************
 * @file   test_foc_sensored_driver.c
 *
 * @brief  Source file for the sensored FOC driver tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <string.h>

/* Inter-component Headers */
#include "foc_sensored.h"
#include "hal.h"
#include "math_utils.h"
#include "motor.h"
#include "unity.h"

/* Intra-component Headers */
#include "hal_mock.h"
#include "test_foc_sensored_driver.h"

#define TEST_BUS_VOLTAGE 24.0f /**< Mock DC bus (V) */

/* Bring up a running FOC motor with the rotor at 0 rad and no current */
static struct FOCSensoredData_t *init_running_motor(struct Motor_t *motor, struct MotorConfig_t *config) {
  memset(motor, 0, sizeof(*motor));
  memset(config, 0, sizeof(*config));
  config->pole_pairs = 1;
  config->max_current = 20.0f;
  config->max_voltage = 48.0f;
  config->max_velocity = 1000.0f;
  config->torque_constant = 0.1f;

  foc_sensored_create_driver(motor);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor->driver.init(motor, config));

  struct FOCSensoredData_t *foc = (struct FOCSensoredData_t *)motor->private_data;
  TEST_ASSERT_EQUAL(MOTOR_MODE_RUNNING, foc->mode);
  return foc;
}

void test_foc_current_loop_gains_not_swapped() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct FOCSensoredData_t *foc = init_running_motor(&motor, &config);

  /* dt = 0 so only the proportional term acts, 1A of q error times kp = 2 gives 2V */
  motor.driver.set_current(&motor, 1.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&motor));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, FOC_PID_DEFAULT_Q_KP, foc->vq);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, foc->vd);
}

void test_foc_voltage_mode_drives_q_axis() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct FOCSensoredData_t *foc = init_running_motor(&motor, &config);

  motor.driver.set_voltage(&motor, 3.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&motor));

  /* At θ = 0 the q-axis is β, so the whole command lands on β */
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, foc->v_alpha);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.0f, foc->v_beta);
}

void test_foc_pwm_matches_voltage_command() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct FOCSensoredData_t *foc = init_running_motor(&motor, &config);

  motor.driver.set_voltage(&motor, 3.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&motor));

  /* Line voltages from the duties must equal the inverse Clarke of the αβ command */
  float *duties = hal_mock_get_test_pwm_duty_cycles();
  float va = foc->v_alpha;
  float vb = (-0.5f * foc->v_alpha) + (SQRT3_OVER_2 * foc->v_beta);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, va - vb, (duties[MOTOR_PHASE_A] - duties[MOTOR_PHASE_B]) * TEST_BUS_VOLTAGE);
}

void test_foc_negative_overcurrent_trips() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct FOCSensoredData_t *foc = init_running_motor(&motor, &config);

  hal_mock_set_test_phase_current(MOTOR_PHASE_B, -25.0f);
  TEST_ASSERT_EQUAL(MOTOR_OVERCURRENT_ERROR, motor_run(&motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, foc->mode);
}

void run_foc_sensored_driver_tests() {
  RUN_TEST(test_foc_current_loop_gains_not_swapped);
  RUN_TEST(test_foc_voltage_mode_drives_q_axis);
  RUN_TEST(test_foc_pwm_matches_voltage_command);
  RUN_TEST(test_foc_negative_overcurrent_trips);
}
