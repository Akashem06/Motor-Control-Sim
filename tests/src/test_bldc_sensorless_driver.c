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
#include "bldc_6step_common.h"
#include "bldc_6step_sensorless.h"
#include "hal.h"
#include "motor.h"
#include "unity.h"

/* Intra-component Headers */
#include "hal_mock.h"
#include "test_bldc_sensorless_driver.h"
#include "test_helpers.h"

#define ZC_MARGIN 0.6f            /**< BEMF this far past threshold plus hysteresis counts as crossed (V) */
#define STEADY_PERIOD_US 4000U    /**< Zero crossing interval in the revolution tests (us) */
#define NUM_REVOLUTION_STEPS 12U  /**< Two electrical revolutions */

static struct MotorConfig_t s_config;
static struct Motor_t s_motor;

static struct BLDC6StepSensorlessData_t *start_motor(void) {
  test_config_defaults(&s_config);
  return test_start_sensorless(&s_motor, &s_config);
}

/* The edge the floating phase should show next, forward even steps fall and odd steps rise, reverse flips */
static ZeroCrossingState_t expected_edge(uint8_t step, bool direction) {
  bool rising = ((step % 2U) == 1U) ? direction : !direction;
  return rising ? ZC_STATE_RISING : ZC_STATE_FALLING;
}

/* BEMF on the floating phase that clearly crosses in the expected direction */
static float crossed_bemf(const struct BLDC6StepSensorlessData_t *bldc) {
  float magnitude = bldc->zc_threshold + ZC_MARGIN;
  return (bldc->zc_state == ZC_STATE_RISING) ? magnitude : -magnitude;
}

/* Present a zero crossing at time now, then let the scheduled commutation fire */
static void zero_crossing_then_commutate(struct BLDC6StepSensorlessData_t *bldc, uint32_t now) {
  hal_mock_set_test_micros(now);
  bldc->bemf_filtered[_6step_bldc_determine_floating_phase(bldc->step)] = crossed_bemf(bldc);
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_TRUE(bldc->commutation_pending);

  hal_mock_set_test_micros(bldc->next_commutation_time);
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_FALSE(bldc->commutation_pending);
}

/* Run steady zero crossings STEADY_PERIOD_US apart and check every step, edge and the final speed */
static void run_revolution(struct BLDC6StepSensorlessData_t *bldc) {
  float sign = bldc->direction ? 1.0f : -1.0f;
  uint32_t zc_time = bldc->last_commutation_time + (STEADY_PERIOD_US / 2U);

  for (uint32_t i = 0U; i < NUM_REVOLUTION_STEPS; i++) {
    uint8_t step = bldc->step;
    TEST_ASSERT_EQUAL(expected_edge(step, bldc->direction), bldc->zc_state);

    zero_crossing_then_commutate(bldc, zc_time);
    uint8_t next = bldc->direction ? (uint8_t)((step + 1U) % NUM_COMMUTATION_STEPS) : (uint8_t)((step + NUM_COMMUTATION_STEPS - 1U) % NUM_COMMUTATION_STEPS);
    TEST_ASSERT_EQUAL_UINT8(next, bldc->step);
    zc_time += STEADY_PERIOD_US;
  }

  /* 60 electrical degrees every 4ms with 1 pole pair is (π/3) / 0.004 = 261.8 rad/s */
  TEST_ASSERT_EQUAL_UINT32(STEADY_PERIOD_US, bldc->commutation_period);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, sign * 261.8f, bldc->estimated_speed);
}

static void test_bldc_sensorless_driver_init_success(void) {
  start_motor();
  TEST_ASSERT_TRUE(s_motor.state.is_initialized);
  TEST_ASSERT_EQUAL(s_config.control_mode, s_motor.control_mode);
}

static void test_bldc_sensorless_driver_init_null_config(void) {
  memset(&s_motor, 0, sizeof(s_motor));
  bldc_6step_sensorless_create_driver(&s_motor);
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, s_motor.driver.init(&s_motor, NULL));
}

static void test_bldc_sensorless_driver_init_hal_failure(void) {
  test_config_defaults(&s_config);
  memset(&s_motor, 0, sizeof(s_motor));
  bldc_6step_sensorless_create_driver(&s_motor);
  hal_mock_set_init_result(false);

  TEST_ASSERT_EQUAL(MOTOR_INIT_ERROR, s_motor.driver.init(&s_motor, &s_config));
  TEST_ASSERT_FALSE(s_motor.state.is_initialized);
}

static void test_bldc_sensorless_driver_deinit(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.deinit(&s_motor));
  TEST_ASSERT_FALSE(s_motor.state.is_initialized);
  TEST_ASSERT_EQUAL(MOTOR_MODE_STOPPED, bldc->mode);
  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, hal_mock_get_test_gpio_states()[phase]);
  }
}

static void test_bldc_sensorless_driver_update_state_current_loop(void) {
  test_config_defaults(&s_config);
  s_config.control_mode = CONTROL_MODE_CURRENT;
  s_config.current_pid_config = test_pid_p_only(0.1f, -1.0f, 1.0f);
  struct BLDC6StepSensorlessData_t *bldc = test_start_sensorless(&s_motor, &s_config);
  s_motor.driver.set_current(&s_motor, 10.0f);

  /* 2A through the conducting pair against a 10A setpoint at kp 0.1 is 0.8 duty */
  MotorPhase_t high_phase, low_phase;
  _6step_bldc_get_driven_phases(bldc->step, &high_phase, &low_phase);
  hal_mock_set_test_phase_current(high_phase, 2.0f);
  hal_mock_set_test_phase_current(low_phase, -2.0f);

  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.update_state(&s_motor));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.8f, bldc->pwm_duty);
}

static void test_bldc_sensorless_driver_update_state_overvoltage(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();
  hal_mock_set_test_dc_voltage(TEST_MAX_VOLTAGE + 1.0f);

  TEST_ASSERT_EQUAL(MOTOR_OVERVOLTAGE_ERROR, s_motor.driver.update_state(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, bldc->mode);
}

static void test_bldc_sensorless_driver_update_state_overcurrent(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();
  hal_mock_set_test_phase_current(MOTOR_PHASE_C, TEST_MAX_CURRENT + 5.0f);

  TEST_ASSERT_EQUAL(MOTOR_OVERCURRENT_ERROR, s_motor.driver.update_state(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, bldc->mode);
}

static void test_bldc_sensorless_driver_commutate_sensorless(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  uint8_t old_step = bldc->step;
  MotorPhase_t floating_phase = _6step_bldc_determine_floating_phase(old_step);

  /* Past blanking, a zero crossing schedules the commutation but does not commutate yet */
  hal_mock_set_test_micros(bldc->last_commutation_time + 2000U);
  bldc->bemf_filtered[floating_phase] = crossed_bemf(bldc);
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_TRUE(bldc->commutation_pending);
  TEST_ASSERT_EQUAL_UINT8(old_step, bldc->step);

  /* 30 electrical degrees later the step advances */
  hal_mock_set_test_micros(bldc->next_commutation_time);
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_FALSE(bldc->commutation_pending);
  TEST_ASSERT_EQUAL_UINT8((old_step + 1U) % NUM_COMMUTATION_STEPS, bldc->step);
}

static void test_bldc_sensorless_driver_commutation_not_early(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();
  uint8_t old_step = bldc->step;

  hal_mock_set_test_micros(bldc->last_commutation_time + 2000U);
  bldc->bemf_filtered[_6step_bldc_determine_floating_phase(old_step)] = crossed_bemf(bldc);
  s_motor.driver.commutate(&s_motor);

  /* One microsecond before the scheduled time nothing moves */
  hal_mock_set_test_micros(bldc->next_commutation_time - 1U);
  s_motor.driver.commutate(&s_motor);
  TEST_ASSERT_TRUE(bldc->commutation_pending);
  TEST_ASSERT_EQUAL_UINT8(old_step, bldc->step);
}

static void test_bldc_sensorless_driver_commutation_across_timer_rollover(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();
  uint8_t old_step = bldc->step;

  /* Scheduled just before the 32-bit counter wraps, the check runs just after */
  bldc->commutation_pending = true;
  bldc->next_commutation_time = 0xFFFFFFF0U;
  hal_mock_set_test_micros(0x00000010U);
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_EQUAL_UINT8((old_step + 1U) % NUM_COMMUTATION_STEPS, bldc->step);
}

static void test_bldc_sensorless_driver_zero_crossing_wrong_edge_ignored(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  hal_mock_set_test_micros(bldc->last_commutation_time + 2000U);
  bldc->bemf_filtered[_6step_bldc_determine_floating_phase(bldc->step)] = -crossed_bemf(bldc);
  s_motor.driver.commutate(&s_motor);
  TEST_ASSERT_FALSE(bldc->commutation_pending);
}

static void test_bldc_sensorless_driver_zero_crossing_inside_hysteresis_ignored(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  /* Just past the threshold but inside the hysteresis band is noise, not a crossing */
  float sign = (bldc->zc_state == ZC_STATE_RISING) ? 1.0f : -1.0f;
  hal_mock_set_test_micros(bldc->last_commutation_time + 2000U);
  bldc->bemf_filtered[_6step_bldc_determine_floating_phase(bldc->step)] = sign * (bldc->zc_threshold + 0.1f);
  s_motor.driver.commutate(&s_motor);
  TEST_ASSERT_FALSE(bldc->commutation_pending);
}

static void test_bldc_sensorless_driver_zero_crossing_blanked(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  /* Right after commutation the demagnetization spike would look like a crossing */
  hal_mock_set_test_micros(bldc->last_commutation_time + 100U);
  bldc->bemf_filtered[_6step_bldc_determine_floating_phase(bldc->step)] = crossed_bemf(bldc);
  s_motor.driver.commutate(&s_motor);
  TEST_ASSERT_FALSE(bldc->commutation_pending);
}

static void test_bldc_sensorless_driver_forward_revolution(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();
  run_revolution(bldc);
}

static void test_bldc_sensorless_driver_reverse_revolution(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  /* Reverse from the current step, re-arm the edge for the new direction */
  bldc->direction = false;
  bldc->zc_state = expected_edge(bldc->step, false);
  run_revolution(bldc);
}

static void test_bldc_sensorless_driver_bemf_relative_to_neutral(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  MotorPhase_t high_phase, low_phase;
  _6step_bldc_get_driven_phases(bldc->step, &high_phase, &low_phase);
  MotorPhase_t floating_phase = _6step_bldc_determine_floating_phase(bldc->step);

  /* Neutral is (12 + 0) / 2 = 6V, so a 9V floating terminal is 3V of BEMF, not 9V */
  hal_mock_set_test_phase_voltage(high_phase, 12.0f);
  hal_mock_set_test_phase_voltage(low_phase, 0.0f);
  hal_mock_set_test_phase_voltage(floating_phase, 9.0f);
  bldc->bemf_filter_seeded = false;

  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.update_state(&s_motor));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 3.0f, bldc->bemf[floating_phase]);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 3.0f, bldc->bemf_filtered[floating_phase]);
}

static void test_bldc_sensorless_driver_bemf_filter_after_seed(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  MotorPhase_t high_phase, low_phase;
  _6step_bldc_get_driven_phases(bldc->step, &high_phase, &low_phase);
  MotorPhase_t floating_phase = _6step_bldc_determine_floating_phase(bldc->step);
  hal_mock_set_test_phase_voltage(high_phase, 12.0f);
  hal_mock_set_test_phase_voltage(low_phase, 0.0f);

  /* Seed at 3V, then a 5V sample only moves the filter by alpha of the difference */
  hal_mock_set_test_phase_voltage(floating_phase, 9.0f);
  bldc->bemf_filter_seeded = false;
  s_motor.driver.update_state(&s_motor);
  hal_mock_set_test_phase_voltage(floating_phase, 11.0f);
  s_motor.driver.update_state(&s_motor);

  float expected = 3.0f + (bldc->bemf_filter_alpha * (5.0f - 3.0f));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, expected, bldc->bemf_filtered[floating_phase]);
}

static void test_bldc_sensorless_driver_stall_detected(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  hal_mock_set_test_micros(bldc->last_commutation_time + 60000U);
  TEST_ASSERT_EQUAL(MOTOR_STALL_ERROR, s_motor.driver.commutate(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, bldc->mode);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, bldc->estimated_speed);
}

static void test_bldc_sensorless_driver_startup_with_min_speed(void) {
  /* The old startup always failed this, its stall check fired right after alignment */
  test_config_defaults(&s_config);
  s_config.min_startup_speed = 10.0f;
  test_start_sensorless(&s_motor, &s_config);
}

static void test_bldc_sensorless_driver_startup_too_slow(void) {
  /* Startup ends near 200 rad/s, asking for more than that must fail cleanly with outputs off */
  test_config_defaults(&s_config);
  s_config.min_startup_speed = 5000.0f;
  memset(&s_motor, 0, sizeof(s_motor));
  bldc_6step_sensorless_create_driver(&s_motor);

  TEST_ASSERT_EQUAL(MOTOR_INIT_ERROR, s_motor.driver.init(&s_motor, &s_config));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, ((struct BLDC6StepSensorlessData_t *)s_motor.private_data)->mode);
  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, hal_mock_get_test_gpio_states()[phase]);
  }
}

static void test_bldc_sensorless_driver_current_loop_uses_conducting_phases(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();

  MotorPhase_t high_phase, low_phase;
  _6step_bldc_get_driven_phases(bldc->step, &high_phase, &low_phase);
  hal_mock_set_test_phase_current(high_phase, 4.0f);
  hal_mock_set_test_phase_current(low_phase, -4.0f);

  s_motor.driver.update_state(&s_motor);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_EXACT, 4.0f, _6step_bldc_get_conducting_current(&s_motor, bldc->step));
}

static void test_bldc_sensorless_driver_update_pwm(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();
  bldc->step = 0U; /* A high, B low, C floating */
  bldc->pwm_duty = 0.5f;

  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.update_pwm(&s_motor));
  uint8_t *states = hal_mock_get_test_gpio_states();
  TEST_ASSERT_EQUAL_FLOAT(0.5f, hal_mock_get_test_pwm_duty_cycles()[MOTOR_PHASE_A]);
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_PWM, states[MOTOR_PHASE_A]);
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_LOW, states[MOTOR_PHASE_B]);
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, states[MOTOR_PHASE_C]);
}

static void test_bldc_sensorless_driver_fault_keeps_outputs_off(void) {
  struct BLDC6StepSensorlessData_t *bldc = start_motor();
  hal_mock_set_test_micros(bldc->last_commutation_time + 60000U);
  s_motor.driver.commutate(&s_motor);

  bldc->pwm_duty = 0.5f;
  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.update_pwm(&s_motor));
  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, hal_mock_get_test_gpio_states()[phase]);
  }
}

static void test_bldc_sensorless_driver_set_voltage(void) {
  start_motor();
  s_motor.driver.set_voltage(&s_motor, 12.0f);
  TEST_ASSERT_EQUAL_FLOAT(12.0f, s_motor.setpoint.voltage);

  s_motor.driver.set_voltage(&s_motor, TEST_MAX_VOLTAGE + 10.0f);
  TEST_ASSERT_EQUAL_FLOAT(TEST_MAX_VOLTAGE, s_motor.setpoint.voltage);
  TEST_ASSERT_EQUAL(CONTROL_MODE_VOLTAGE, s_motor.control_mode);
}

static void test_bldc_sensorless_driver_set_current(void) {
  start_motor();
  s_motor.driver.set_current(&s_motor, 10.0f);
  TEST_ASSERT_EQUAL_FLOAT(10.0f, s_motor.setpoint.current);

  s_motor.driver.set_current(&s_motor, TEST_MAX_CURRENT + 5.0f);
  TEST_ASSERT_EQUAL_FLOAT(TEST_MAX_CURRENT, s_motor.setpoint.current);

  /* Below -max_current, the old fminf let this through */
  s_motor.driver.set_current(&s_motor, -TEST_MAX_CURRENT - 5.0f);
  TEST_ASSERT_EQUAL_FLOAT(-TEST_MAX_CURRENT, s_motor.setpoint.current);
  TEST_ASSERT_EQUAL(CONTROL_MODE_CURRENT, s_motor.control_mode);
}

static void test_bldc_sensorless_driver_set_velocity(void) {
  start_motor();
  s_motor.driver.set_velocity(&s_motor, 500.0f);
  TEST_ASSERT_EQUAL_FLOAT(500.0f, s_motor.setpoint.velocity);

  s_motor.driver.set_velocity(&s_motor, TEST_MAX_VELOCITY + 500.0f);
  TEST_ASSERT_EQUAL_FLOAT(TEST_MAX_VELOCITY, s_motor.setpoint.velocity);
  TEST_ASSERT_EQUAL(CONTROL_MODE_VELOCITY, s_motor.control_mode);
}

static void test_bldc_sensorless_driver_set_position(void) {
  start_motor();
  s_motor.driver.set_position(&s_motor, 1.57f);
  TEST_ASSERT_EQUAL_FLOAT(1.57f, s_motor.setpoint.position);
  TEST_ASSERT_EQUAL(CONTROL_MODE_POSITION, s_motor.control_mode);
}

static void test_bldc_sensorless_driver_set_torque(void) {
  start_motor();
  s_motor.driver.set_torque(&s_motor, 0.5f);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, s_motor.setpoint.torque);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f / TEST_TORQUE_CONSTANT, s_motor.setpoint.current);
  TEST_ASSERT_EQUAL(CONTROL_MODE_TORQUE, s_motor.control_mode);
}

static void test_bldc_sensorless_driver_null_args(void) {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));
  bldc_6step_sensorless_create_driver(&motor);

  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.deinit(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.update_state(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.commutate(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.update_pwm(NULL));
}

void run_bldc_sensorless_driver_tests(void) {
  RUN_TEST(test_bldc_sensorless_driver_init_success);
  RUN_TEST(test_bldc_sensorless_driver_init_null_config);
  RUN_TEST(test_bldc_sensorless_driver_init_hal_failure);
  RUN_TEST(test_bldc_sensorless_driver_deinit);
  RUN_TEST(test_bldc_sensorless_driver_update_state_current_loop);
  RUN_TEST(test_bldc_sensorless_driver_update_state_overvoltage);
  RUN_TEST(test_bldc_sensorless_driver_update_state_overcurrent);
  RUN_TEST(test_bldc_sensorless_driver_commutate_sensorless);
  RUN_TEST(test_bldc_sensorless_driver_commutation_not_early);
  RUN_TEST(test_bldc_sensorless_driver_commutation_across_timer_rollover);
  RUN_TEST(test_bldc_sensorless_driver_zero_crossing_wrong_edge_ignored);
  RUN_TEST(test_bldc_sensorless_driver_zero_crossing_inside_hysteresis_ignored);
  RUN_TEST(test_bldc_sensorless_driver_zero_crossing_blanked);
  RUN_TEST(test_bldc_sensorless_driver_forward_revolution);
  RUN_TEST(test_bldc_sensorless_driver_reverse_revolution);
  RUN_TEST(test_bldc_sensorless_driver_bemf_relative_to_neutral);
  RUN_TEST(test_bldc_sensorless_driver_bemf_filter_after_seed);
  RUN_TEST(test_bldc_sensorless_driver_stall_detected);
  RUN_TEST(test_bldc_sensorless_driver_startup_with_min_speed);
  RUN_TEST(test_bldc_sensorless_driver_startup_too_slow);
  RUN_TEST(test_bldc_sensorless_driver_current_loop_uses_conducting_phases);
  RUN_TEST(test_bldc_sensorless_driver_update_pwm);
  RUN_TEST(test_bldc_sensorless_driver_fault_keeps_outputs_off);
  RUN_TEST(test_bldc_sensorless_driver_set_voltage);
  RUN_TEST(test_bldc_sensorless_driver_set_current);
  RUN_TEST(test_bldc_sensorless_driver_set_velocity);
  RUN_TEST(test_bldc_sensorless_driver_set_position);
  RUN_TEST(test_bldc_sensorless_driver_set_torque);
  RUN_TEST(test_bldc_sensorless_driver_null_args);
}
