/*******************************************************************************************************************************
 * @file   test_bldc_sensorless_driver.c
 *
 * @brief  Source file for the sensorless BLDC driver tests
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Inter-component Headers */
#include "bldc_6step_sensorless.h"
#include "hal.h"
#include "motor.h"
#include "pid.h"
#include "unity.h"

/* Intra-component Headers */
#include "hal_mock.h"
#include "test_bldc_sensorless_driver.h"

void bldc_sensorless_driver_test_set_up() {}

void bldc_sensorless_driver_test_tear_down() {}

/* Helper: Prepare a valid motor configuration */
static void prepare_valid_config(struct MotorConfig_t *config) {
  memset(config, 0, sizeof(*config));
  config->type = MOTOR_TYPE_BLDC;
  config->control_method = CONTROL_METHOD_SENSORLESS;
  config->pole_pairs = 1;
  config->phase_resistance = 0.1f;
  config->phase_inductance = 0.0001f;
  config->max_current = 20.0f;
  config->max_voltage = 24.0f;
  config->max_velocity = 1000.0f;
  config->torque_constant = 0.1f;

  config->pwm_config.frequency = 20000;
  config->pwm_config.dead_time_ns = 1000;
  config->pwm_config.resolution = 12;
  config->pwm_config.complementary_output = true;

  config->adc_config.sampling_freq = 20000;
  config->adc_config.resolution = 12;
  config->adc_config.v_ref = 3.3f;
  config->adc_config.current_gain = 0.1f;
  config->adc_config.voltage_gain = 0.1f;
}

void test_bldc_sensorless_driver_init_success() {
  struct Motor_t motor;
  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  hal_mock_set_test_micros(1000);
  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);
  TEST_ASSERT_TRUE(motor.state.is_initialized);
  TEST_ASSERT_NOT_NULL(motor.private_data);
}

void test_bldc_sensorless_driver_init_null_config() {
  struct Motor_t motor;
  bldc_6step_sensorless_create_driver(&motor);

  MotorError_t err = motor.driver.init(&motor, NULL);
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, err);
}

void test_bldc_sensorless_driver_deinit() {
  struct Motor_t motor;
  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  hal_mock_set_test_micros(1000);
  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);
  err = motor.driver.deinit(&motor);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);
  TEST_ASSERT_FALSE(motor.state.is_initialized);
}

void test_bldc_sensorless_driver_update_state_normal() {
  struct Motor_t motor;
  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  config.control_mode = CONTROL_MODE_CURRENT;

  hal_mock_set_test_micros(1000);
  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  for (int i = 0; i < NUM_MOTOR_PHASES; i++) {
    hal_mock_set_test_phase_voltage(i, 12.0f); /* below max_voltage */
    hal_mock_set_test_phase_current(i, 5.0f);  /* below max_current */
  }

  motor.control.current = (struct PidController_t){ 0 };
  motor.setpoint.current = 10.0f;
  motor.state.last_update_time = 1000;

  hal_mock_set_test_micros(2000); /* simulate 1ms later */

  err = motor.driver.update_state(&motor);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);
}

void test_bldc_sensorless_driver_update_state_overvoltage() {
  struct Motor_t motor;
  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);
  config.control_mode = CONTROL_MODE_CURRENT;

  hal_mock_set_test_micros(1000);
  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  struct BLDC6StepSensorlessData_t *bldc = (struct BLDC6StepSensorlessData_t *)motor.private_data;
  bldc->mode = MOTOR_MODE_RUNNING;

  /* Bus above max_voltage */
  hal_mock_set_test_dc_voltage(30.0f);

  for (int i = 0; i < NUM_MOTOR_PHASES; i++) {
    hal_mock_set_test_phase_voltage(i, 12.0f);
  }

  for (int i = 0; i < NUM_MOTOR_PHASES; i++) {
    hal_mock_set_test_phase_current(i, 5.0f);
  }

  hal_mock_set_test_micros(2000);

  err = motor.driver.update_state(&motor);
  TEST_ASSERT_EQUAL(MOTOR_OVERVOLTAGE_ERROR, err);
}

void test_bldc_sensorless_driver_update_state_overcurrent() {
  struct Motor_t motor;
  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);
  config.control_mode = CONTROL_MODE_CURRENT;

  hal_mock_set_test_micros(1000);
  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  struct BLDC6StepSensorlessData_t *bldc = (struct BLDC6StepSensorlessData_t *)motor.private_data;
  bldc->mode = MOTOR_MODE_RUNNING;

  for (int i = 0; i < NUM_MOTOR_PHASES; i++) {
    hal_mock_set_test_phase_voltage(i, 12.0f);
  }

  /* Set one phase current above max */
  hal_mock_set_test_phase_current(MOTOR_PHASE_C, 25.0f);

  for (int i = 0; i < NUM_MOTOR_PHASES; i++) {
    if (i != 2) {
      hal_mock_set_test_phase_current(i, 5.0f);
    }
  }

  hal_mock_set_test_micros(2000);

  err = motor.driver.update_state(&motor);
  TEST_ASSERT_EQUAL(MOTOR_OVERCURRENT_ERROR, err);
}

/* Bring up a running sensorless motor and return its private data */
static struct BLDC6StepSensorlessData_t *init_running_motor(struct Motor_t *motor, struct MotorConfig_t *config) {
  memset(motor, 0, sizeof(*motor));
  bldc_6step_sensorless_create_driver(motor);
  prepare_valid_config(config);

  TEST_ASSERT_EQUAL(MOTOR_OK, motor->driver.init(motor, config));

  struct BLDC6StepSensorlessData_t *bldc = (struct BLDC6StepSensorlessData_t *)motor->private_data;
  TEST_ASSERT_EQUAL(MOTOR_MODE_RUNNING, bldc->mode);
  return bldc;
}

void test_bldc_sensorless_driver_commutate_sensorless() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensorlessData_t *bldc = init_running_motor(&motor, &config);

  uint8_t old_step = bldc->step;
  MotorPhase_t floating_phase = _6step_bldc_determine_floating_phase(old_step);
  float crossed = (bldc->zc_state == ZC_STATE_RISING) ? (bldc->zc_threshold + 0.6f) : -(bldc->zc_threshold + 0.6f);

  /* Past blanking, a zero crossing schedules the commutation but does not commutate yet */
  hal_mock_set_test_micros(bldc->last_commutation_time + 2000U);
  bldc->bemf_filtered[floating_phase] = crossed;
  TEST_ASSERT_EQUAL(MOTOR_OK, motor.driver.commutate(&motor));
  TEST_ASSERT_TRUE(bldc->commutation_pending);
  TEST_ASSERT_EQUAL(old_step, bldc->step);

  /* 30 electrical degrees later the step advances */
  hal_mock_set_test_micros(bldc->next_commutation_time);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor.driver.commutate(&motor));
  TEST_ASSERT_FALSE(bldc->commutation_pending);
  TEST_ASSERT_EQUAL((old_step + 1U) % NUM_COMMUTATION_STEPS, bldc->step);
}

void test_bldc_sensorless_driver_zero_crossing_wrong_edge_ignored() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensorlessData_t *bldc = init_running_motor(&motor, &config);

  MotorPhase_t floating_phase = _6step_bldc_determine_floating_phase(bldc->step);
  float wrong_edge = (bldc->zc_state == ZC_STATE_RISING) ? -5.0f : 5.0f;

  hal_mock_set_test_micros(bldc->last_commutation_time + 2000U);
  bldc->bemf_filtered[floating_phase] = wrong_edge;
  motor.driver.commutate(&motor);
  TEST_ASSERT_FALSE(bldc->commutation_pending);
}

void test_bldc_sensorless_driver_zero_crossing_blanked() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensorlessData_t *bldc = init_running_motor(&motor, &config);

  MotorPhase_t floating_phase = _6step_bldc_determine_floating_phase(bldc->step);
  float crossed = (bldc->zc_state == ZC_STATE_RISING) ? 5.0f : -5.0f;

  /* Right after commutation the demagnetization spike would look like a crossing */
  hal_mock_set_test_micros(bldc->last_commutation_time + 100U);
  bldc->bemf_filtered[floating_phase] = crossed;
  motor.driver.commutate(&motor);
  TEST_ASSERT_FALSE(bldc->commutation_pending);
}

void test_bldc_sensorless_driver_expected_edges_alternate() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensorlessData_t *bldc = init_running_motor(&motor, &config);

  /* Forward, step 0 floating C falls, step 1 floating B rises */
  ZeroCrossingState_t expected = ((bldc->step % 2U) == 1U) ? ZC_STATE_RISING : ZC_STATE_FALLING;
  TEST_ASSERT_EQUAL(expected, bldc->zc_state);
}

void test_bldc_sensorless_driver_bemf_relative_to_neutral() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensorlessData_t *bldc = init_running_motor(&motor, &config);

  MotorPhase_t high_phase, low_phase;
  _6step_bldc_get_driven_phases(bldc->step, &high_phase, &low_phase);
  MotorPhase_t floating_phase = _6step_bldc_determine_floating_phase(bldc->step);

  /* Neutral is (12 + 0) / 2 = 6V, so a 9V floating terminal is 3V of BEMF, not 9V */
  hal_mock_set_test_phase_voltage(high_phase, 12.0f);
  hal_mock_set_test_phase_voltage(low_phase, 0.0f);
  hal_mock_set_test_phase_voltage(floating_phase, 9.0f);
  bldc->bemf_filter_seeded = false;

  TEST_ASSERT_EQUAL(MOTOR_OK, motor.driver.update_state(&motor));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.0f, bldc->bemf[floating_phase]);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.0f, bldc->bemf_filtered[floating_phase]);
}

void test_bldc_sensorless_driver_stall_detected() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensorlessData_t *bldc = init_running_motor(&motor, &config);

  hal_mock_set_test_micros(bldc->last_commutation_time + 60000U);
  TEST_ASSERT_EQUAL(MOTOR_STALL_ERROR, motor.driver.commutate(&motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, bldc->mode);
}

void test_bldc_sensorless_driver_startup_with_min_speed() {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));
  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  /* The old startup always failed this, its stall check fired right after alignment */
  config.min_startup_speed = 10.0f;
  TEST_ASSERT_EQUAL(MOTOR_OK, motor.driver.init(&motor, &config));
}

void test_bldc_sensorless_driver_current_loop_uses_conducting_phases() {
  struct Motor_t motor;
  struct MotorConfig_t config;
  struct BLDC6StepSensorlessData_t *bldc = init_running_motor(&motor, &config);

  MotorPhase_t high_phase, low_phase;
  _6step_bldc_get_driven_phases(bldc->step, &high_phase, &low_phase);
  hal_mock_set_test_phase_current(high_phase, 4.0f);
  hal_mock_set_test_phase_current(low_phase, -4.0f);

  motor.driver.update_state(&motor);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, _6step_bldc_get_conducting_current(&motor, bldc->step));
}

void test_bldc_sensorless_driver_update_pwm() {
  hal_mock_reset();

  struct Motor_t motor;
  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);
  config.control_method = CONTROL_METHOD_SENSORLESS;

  hal_mock_set_test_micros(1000);
  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  /* Set a known commutation step and PWM duty */
  struct BLDC6StepSensorlessData_t *bldc = (struct BLDC6StepSensorlessData_t *)motor.private_data;
  bldc->step = 0; /* using commutation table row 0: {1,0,0,1,0,0} */
  bldc->pwm_duty = 0.5f;

  err = motor.driver.update_pwm(&motor);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);
  /* According to the commutation table row 0:
       - MOTOR_PHASE_A: high, PWM should be set to 0.5
       - MOTOR_PHASE_B: low  → GPIO low (state == 1)
       - MOTOR_PHASE_C: float → GPIO float (state == 0)
  */
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.5f, hal_mock_get_test_pwm_duty_cycles()[MOTOR_PHASE_A]);
  TEST_ASSERT_EQUAL(1U, hal_mock_get_test_gpio_states()[MOTOR_PHASE_B]);
  TEST_ASSERT_EQUAL(0U, hal_mock_get_test_gpio_states()[MOTOR_PHASE_C]);
}

/* Test: bldc_set_voltage clamps the setpoint appropriately */
void test_bldc_sensorless_driver_set_voltage() {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));

  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  motor.driver.set_voltage(&motor, 12.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 12.0f, motor.setpoint.voltage);

  motor.driver.set_voltage(&motor, 30.0f); /* above max_voltage */
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 24.0f, motor.setpoint.voltage);
}

void test_bldc_sensorless_driver_set_current() {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));

  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  motor.driver.set_current(&motor, 10.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, motor.setpoint.current);

  motor.driver.set_current(&motor, 25.0f); /* above max_current */
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 20.0f, motor.setpoint.current);

  motor.driver.set_current(&motor, -25.0f); /* below -max_current, the old fminf let this through */
  TEST_ASSERT_FLOAT_WITHIN(0.001f, -20.0f, motor.setpoint.current);
  TEST_ASSERT_EQUAL(CONTROL_MODE_CURRENT, motor.control_mode);
}

void test_bldc_sensorless_driver_set_velocity() {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));

  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  config.max_velocity = 1000.0f;
  config.max_current = 20.0f;

  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  /* Within limits */
  motor.driver.set_velocity(&motor, 500.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 500.0f, motor.setpoint.velocity);

  /* Above maximum */
  motor.driver.set_velocity(&motor, 1500.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1000.0f, motor.setpoint.velocity);
}

void test_bldc_sensorless_driver_set_position() {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));

  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  motor.driver.set_position(&motor, 1.57f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.57f, motor.setpoint.position);
}

void test_bldc_sensorless_driver_set_torque() {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));

  bldc_6step_sensorless_create_driver(&motor);

  struct MotorConfig_t config;
  prepare_valid_config(&config);

  MotorError_t err = motor.driver.init(&motor, &config);
  TEST_ASSERT_EQUAL(MOTOR_OK, err);

  motor.driver.set_torque(&motor, 5.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, motor.setpoint.torque);
}

void run_bldc_sensorless_driver_tests() {
  RUN_TEST(test_bldc_sensorless_driver_init_success);
  RUN_TEST(test_bldc_sensorless_driver_init_null_config);
  RUN_TEST(test_bldc_sensorless_driver_deinit);
  RUN_TEST(test_bldc_sensorless_driver_update_state_normal);
  RUN_TEST(test_bldc_sensorless_driver_update_state_overvoltage);
  RUN_TEST(test_bldc_sensorless_driver_update_state_overcurrent);
  RUN_TEST(test_bldc_sensorless_driver_commutate_sensorless);
  RUN_TEST(test_bldc_sensorless_driver_zero_crossing_wrong_edge_ignored);
  RUN_TEST(test_bldc_sensorless_driver_zero_crossing_blanked);
  RUN_TEST(test_bldc_sensorless_driver_expected_edges_alternate);
  RUN_TEST(test_bldc_sensorless_driver_bemf_relative_to_neutral);
  RUN_TEST(test_bldc_sensorless_driver_stall_detected);
  RUN_TEST(test_bldc_sensorless_driver_startup_with_min_speed);
  RUN_TEST(test_bldc_sensorless_driver_current_loop_uses_conducting_phases);
  RUN_TEST(test_bldc_sensorless_driver_update_pwm);
  RUN_TEST(test_bldc_sensorless_driver_set_voltage);
  RUN_TEST(test_bldc_sensorless_driver_set_current);
  RUN_TEST(test_bldc_sensorless_driver_set_velocity);
  RUN_TEST(test_bldc_sensorless_driver_set_position);
  RUN_TEST(test_bldc_sensorless_driver_set_torque);
}
