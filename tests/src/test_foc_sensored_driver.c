/*******************************************************************************************************************************
 * @file   test_foc_sensored_driver.c
 *
 * @brief  Source file for the sensored FOC driver tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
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
#include "test_helpers.h"

#define NUM_ANGLE_SAMPLES 72U /**< Rotor angles swept per revolution */

static struct MotorConfig_t s_config;
static struct Motor_t s_motor;

/* Running FOC motor, rotor at 0 rad, no current. The mock clock does not move, so dt is 0 and only kp acts */
static struct FOCSensoredData_t *start_motor(void) {
  test_config_defaults(&s_config);
  s_config.type = MOTOR_TYPE_PMSM;
  s_config.control_method = CONTROL_METHOD_FOC;
  return test_start_foc(&s_motor, &s_config);
}

static void assert_outputs_off(void) {
  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, hal_mock_get_test_gpio_states()[phase]);
  }
}

static void test_foc_current_loop_gains_not_swapped(void) {
  struct FOCSensoredData_t *foc = start_motor();

  /* 1A of q error times kp = 2 gives 2V, the old swap gave kp 0 */
  s_motor.driver.set_current(&s_motor, 1.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, FOC_PID_DEFAULT_Q_KP, foc->vq);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.0f, foc->vd);
}

static void test_foc_voltage_mode_drives_q_axis(void) {
  struct FOCSensoredData_t *foc = start_motor();

  s_motor.driver.set_voltage(&s_motor, 3.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));

  /* At θ = 0 the q-axis is β, so the whole command lands on β */
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.0f, foc->v_alpha);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 3.0f, foc->v_beta);
}

static void test_foc_measured_currents_in_rotor_frame(void) {
  struct FOCSensoredData_t *foc = start_motor();
  s_config.pole_pairs = 3U;
  s_motor.driver.set_current(&s_motor, 0.0f);

  /* Mechanical 0.5 rad with 3 pole pairs is 1.5 rad electrical, 3A on q must read back as id 0, iq 3 */
  hal_mock_set_test_encoder(0.5f, 0.0f);
  test_set_dq_currents(0.0f, 3.0f, 1.5f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 1.5f, foc->electrical_angle);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, foc->id);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.0f, foc->iq);
}

static void test_foc_pwm_matches_voltage_command(void) {
  struct FOCSensoredData_t *foc = start_motor();

  s_motor.driver.set_voltage(&s_motor, 3.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));

  /* Line voltages from the duties must equal the inverse Clarke of the αβ command */
  float *duties = hal_mock_get_test_pwm_duty_cycles();
  float va = foc->v_alpha;
  float vb = (-0.5f * foc->v_alpha) + (SQRT3_OVER_2 * foc->v_beta);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_LOOSE, va - vb, (duties[MOTOR_PHASE_A] - duties[MOTOR_PHASE_B]) * TEST_BUS_VOLTAGE);
}

static void test_foc_zero_command_is_centered(void) {
  start_motor();
  s_motor.driver.set_voltage(&s_motor, 0.0f);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));

  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, hal_mock_get_test_pwm_duty_cycles()[phase]);
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_PWM, hal_mock_get_test_gpio_states()[phase]);
  }
}

static void test_foc_duties_in_range_every_angle(void) {
  start_motor();
  s_motor.driver.set_voltage(&s_motor, TEST_BUS_VOLTAGE);

  /* A full bus command is past the linear limit at every rotor angle, the duties must stay valid */
  for (uint32_t i = 0U; i < NUM_ANGLE_SAMPLES; i++) {
    hal_mock_set_test_encoder((MATH_TWO_PI * (float)i) / (float)NUM_ANGLE_SAMPLES, 0.0f);
    TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));
    for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
      float duty = hal_mock_get_test_pwm_duty_cycles()[phase];
      TEST_ASSERT_TRUE(duty >= -1e-5f && duty <= 1.0f + 1e-5f);
    }
  }
}

static void test_foc_velocity_loop_sign(void) {
  struct FOCSensoredData_t *foc = start_motor();
  s_config.velocity_pid_config = test_pid_p_only(0.01f, -TEST_MAX_CURRENT, TEST_MAX_CURRENT);

  /* Below the target speed the loop asks for forward torque, above it for braking torque */
  s_motor.driver.set_velocity(&s_motor, 100.0f);
  motor_run(&s_motor);
  TEST_ASSERT_TRUE(foc->vq > 0.0f);

  s_motor.driver.set_velocity(&s_motor, -100.0f);
  motor_run(&s_motor);
  TEST_ASSERT_TRUE(foc->vq < 0.0f);
}

static void test_foc_position_cascade_sign(void) {
  struct FOCSensoredData_t *foc = start_motor();
  s_config.position_pid_config = test_pid_p_only(10.0f, -TEST_MAX_VELOCITY, TEST_MAX_VELOCITY);
  s_config.velocity_pid_config = test_pid_p_only(0.01f, -TEST_MAX_CURRENT, TEST_MAX_CURRENT);

  /* 1 rad of position error becomes 10 rad/s of velocity setpoint, then forward torque */
  s_motor.driver.set_position(&s_motor, 1.0f);
  motor_run(&s_motor);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 10.0f, s_motor.setpoint.velocity);
  TEST_ASSERT_TRUE(foc->vq > 0.0f);
}

static void test_foc_position_velocity_setpoint_clamped(void) {
  start_motor();
  s_config.position_pid_config = test_pid_p_only(10000.0f, -1.0e6f, 1.0e6f);

  s_motor.driver.set_position(&s_motor, 100.0f);
  motor_run(&s_motor);
  TEST_ASSERT_EQUAL_FLOAT(TEST_MAX_VELOCITY, s_motor.setpoint.velocity);
}

static void test_foc_torque_mode(void) {
  struct FOCSensoredData_t *foc = start_motor();

  /* 0.5 Nm at 0.1 Nm/A is 5A on q, times kp 2 is 10V */
  s_motor.driver.set_torque(&s_motor, 0.5f);
  motor_run(&s_motor);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 10.0f, foc->vq);
}

static void test_foc_iq_reference_clamped(void) {
  struct FOCSensoredData_t *foc = start_motor();

  /* 10 Nm needs 100A, the reference stops at max_current so vq is kp * 20 */
  s_motor.driver.set_torque(&s_motor, 10.0f);
  motor_run(&s_motor);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, FOC_PID_DEFAULT_Q_OUTPUT_MAX, foc->vq);
}

static void test_foc_field_weakening_only_outside_current_mode(void) {
  struct FOCSensoredData_t *foc = start_motor();
  s_config.velocity_pid_config = test_pid_p_only(1.0f, -TEST_MAX_CURRENT, TEST_MAX_CURRENT);

  /* Saturated q voltage on the first run, field weakening reacts on the second */
  s_motor.driver.set_velocity(&s_motor, TEST_MAX_VELOCITY);
  motor_run(&s_motor);
  motor_run(&s_motor);
  TEST_ASSERT_TRUE(foc->field_weakening_state.id_ref < 0.0f);

  /* Current mode holds id at 0, the user asked for a current, not a speed */
  start_motor();
  s_motor.driver.set_current(&s_motor, TEST_MAX_CURRENT);
  motor_run(&s_motor);
  motor_run(&s_motor);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, foc->field_weakening_state.id_ref);
}

static void test_foc_mode_change_resets_current_loops(void) {
  struct FOCSensoredData_t *foc = start_motor();
  s_motor.driver.set_current(&s_motor, 5.0f);
  foc->current_q.integral = 4.0f;
  foc->current_d.integral = -1.0f;

  s_motor.driver.set_velocity(&s_motor, 10.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, foc->current_q.integral);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, foc->current_d.integral);
}

static void test_foc_setters_clamp(void) {
  start_motor();
  s_motor.driver.set_current(&s_motor, 50.0f);
  TEST_ASSERT_EQUAL_FLOAT(TEST_MAX_CURRENT, s_motor.setpoint.current);
  s_motor.driver.set_velocity(&s_motor, -5000.0f);
  TEST_ASSERT_EQUAL_FLOAT(-TEST_MAX_VELOCITY, s_motor.setpoint.velocity);
  s_motor.driver.set_voltage(&s_motor, 100.0f);
  TEST_ASSERT_EQUAL_FLOAT(TEST_MAX_VOLTAGE, s_motor.setpoint.voltage);
}

static void test_foc_negative_overcurrent_trips(void) {
  struct FOCSensoredData_t *foc = start_motor();

  hal_mock_set_test_phase_current(MOTOR_PHASE_B, -TEST_MAX_CURRENT - 5.0f);
  TEST_ASSERT_EQUAL(MOTOR_OVERCURRENT_ERROR, motor_run(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, foc->mode);
}

static void test_foc_fault_keeps_outputs_off(void) {
  struct FOCSensoredData_t *foc = start_motor();
  s_motor.driver.set_voltage(&s_motor, 5.0f);

  hal_mock_set_test_dc_voltage(TEST_MAX_VOLTAGE + 1.0f);
  TEST_ASSERT_EQUAL(MOTOR_OVERVOLTAGE_ERROR, motor_run(&s_motor));

  hal_mock_set_test_dc_voltage(TEST_BUS_VOLTAGE);
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_run(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, foc->mode);
  assert_outputs_off();
}

static void test_foc_zero_bus_stops_modulator(void) {
  struct FOCSensoredData_t *foc = start_motor();
  s_motor.driver.set_voltage(&s_motor, 5.0f);

  /* No bus reading means SVPWM cannot normalize, the driver must stop instead of writing garbage */
  hal_mock_set_test_dc_voltage(0.0f);
  TEST_ASSERT_EQUAL(MOTOR_INTERNAL_ERROR, motor_run(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_ERROR, foc->mode);
  assert_outputs_off();
}

static void test_foc_init_hal_failure(void) {
  test_config_defaults(&s_config);
  memset(&s_motor, 0, sizeof(s_motor));
  foc_sensored_create_driver(&s_motor);
  hal_mock_set_init_result(false);

  TEST_ASSERT_EQUAL(MOTOR_INIT_ERROR, s_motor.driver.init(&s_motor, &s_config));
  TEST_ASSERT_FALSE(s_motor.state.is_initialized);
}

static void test_foc_deinit(void) {
  struct FOCSensoredData_t *foc = start_motor();
  s_motor.driver.set_voltage(&s_motor, 5.0f);
  motor_run(&s_motor);

  TEST_ASSERT_EQUAL(MOTOR_OK, s_motor.driver.deinit(&s_motor));
  TEST_ASSERT_EQUAL(MOTOR_MODE_STOPPED, foc->mode);
  TEST_ASSERT_FALSE(s_motor.state.is_initialized);
  assert_outputs_off();
}

static void test_foc_null_args(void) {
  struct Motor_t motor;
  memset(&motor, 0, sizeof(motor));
  foc_sensored_create_driver(&motor);
  test_config_defaults(&s_config);

  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.init(NULL, &s_config));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.init(&motor, NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.deinit(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.update_state(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.commutate(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.update_pwm(NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, motor.driver.set_current(NULL, 1.0f));
}

void run_foc_sensored_driver_tests(void) {
  RUN_TEST(test_foc_current_loop_gains_not_swapped);
  RUN_TEST(test_foc_voltage_mode_drives_q_axis);
  RUN_TEST(test_foc_measured_currents_in_rotor_frame);
  RUN_TEST(test_foc_pwm_matches_voltage_command);
  RUN_TEST(test_foc_zero_command_is_centered);
  RUN_TEST(test_foc_duties_in_range_every_angle);
  RUN_TEST(test_foc_velocity_loop_sign);
  RUN_TEST(test_foc_position_cascade_sign);
  RUN_TEST(test_foc_position_velocity_setpoint_clamped);
  RUN_TEST(test_foc_torque_mode);
  RUN_TEST(test_foc_iq_reference_clamped);
  RUN_TEST(test_foc_field_weakening_only_outside_current_mode);
  RUN_TEST(test_foc_mode_change_resets_current_loops);
  RUN_TEST(test_foc_setters_clamp);
  RUN_TEST(test_foc_negative_overcurrent_trips);
  RUN_TEST(test_foc_fault_keeps_outputs_off);
  RUN_TEST(test_foc_zero_bus_stops_modulator);
  RUN_TEST(test_foc_init_hal_failure);
  RUN_TEST(test_foc_deinit);
  RUN_TEST(test_foc_null_args);
}
