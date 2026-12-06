/*******************************************************************************************************************************
 * @file   test_helpers.c
 *
 * @brief  Source file for shared test fixtures
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
#include <string.h>

/* Inter-component Headers */
#include "math_utils.h"
#include "unity.h"

/* Intra-component Headers */
#include "hal_mock.h"
#include "test_helpers.h"

void test_config_defaults(struct MotorConfig_t *config) {
  memset(config, 0, sizeof(*config));
  config->type = MOTOR_TYPE_BLDC;
  config->control_method = CONTROL_METHOD_SIX_STEP;
  config->control_mode = CONTROL_MODE_VOLTAGE;
  config->pole_pairs = 1U;
  config->phase_resistance = 0.1f;
  config->phase_inductance = 0.0001f;
  config->max_current = TEST_MAX_CURRENT;
  config->max_voltage = TEST_MAX_VOLTAGE;
  config->max_velocity = TEST_MAX_VELOCITY;
  config->torque_constant = TEST_TORQUE_CONSTANT;

  config->pwm_config.frequency = 20000U;
  config->pwm_config.dead_time_ns = 1000U;
  config->pwm_config.resolution = 12U;
  config->pwm_config.complementary_output = true;

  config->adc_config.sampling_freq = 20000U;
  config->adc_config.resolution = 12U;
  config->adc_config.v_ref = 3.3f;
  config->adc_config.current_gain = 0.1f;
  config->adc_config.voltage_gain = 0.1f;
}

struct BLDC6StepSensorlessData_t *test_start_sensorless(struct Motor_t *motor, struct MotorConfig_t *config) {
  memset(motor, 0, sizeof(*motor));
  bldc_6step_sensorless_create_driver(motor);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor->driver.init(motor, config));

  struct BLDC6StepSensorlessData_t *bldc = (struct BLDC6StepSensorlessData_t *)motor->private_data;
  TEST_ASSERT_NOT_NULL(bldc);
  TEST_ASSERT_EQUAL(MOTOR_MODE_RUNNING, bldc->mode);
  return bldc;
}

struct BLDC6StepSensoredData_t *test_start_sensored(struct Motor_t *motor, struct MotorConfig_t *config, uint8_t hall_state) {
  memset(motor, 0, sizeof(*motor));
  hal_mock_set_test_hall_state(hall_state);
  bldc_6step_sensored_create_driver(motor);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor->driver.init(motor, config));

  struct BLDC6StepSensoredData_t *bldc = (struct BLDC6StepSensoredData_t *)motor->private_data;
  TEST_ASSERT_NOT_NULL(bldc);
  TEST_ASSERT_EQUAL(MOTOR_MODE_RUNNING, bldc->mode);
  return bldc;
}

struct FOCSensoredData_t *test_start_foc(struct Motor_t *motor, struct MotorConfig_t *config) {
  memset(motor, 0, sizeof(*motor));
  foc_sensored_create_driver(motor);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor->driver.init(motor, config));

  struct FOCSensoredData_t *foc = (struct FOCSensoredData_t *)motor->private_data;
  TEST_ASSERT_NOT_NULL(foc);
  TEST_ASSERT_EQUAL(MOTOR_MODE_RUNNING, foc->mode);
  return foc;
}

struct PidConfig_t test_pid_p_only(float kp, float out_min, float out_max) {
  struct PidConfig_t config = {
    .kp = kp,
    .ki = 0.0f,
    .kd = 0.0f,
    .output_min = out_min,
    .output_max = out_max,
    .derivative_ema_alpha = 1.0f,
  };
  return config;
}

void test_set_dq_currents(float id, float iq, float theta_e) {
  float i_alpha = (id * cosf(theta_e)) - (iq * sinf(theta_e));
  float i_beta = (id * sinf(theta_e)) + (iq * cosf(theta_e));

  hal_mock_set_test_phase_current(MOTOR_PHASE_A, i_alpha);
  hal_mock_set_test_phase_current(MOTOR_PHASE_B, (-0.5f * i_alpha) + (SQRT3_OVER_2 * i_beta));
  hal_mock_set_test_phase_current(MOTOR_PHASE_C, (-0.5f * i_alpha) - (SQRT3_OVER_2 * i_beta));
}
