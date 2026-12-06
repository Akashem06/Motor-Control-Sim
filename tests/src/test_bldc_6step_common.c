/*******************************************************************************************************************************
 * @file   test_bldc_6step_common.c
 *
 * @brief  Source file for the shared 6-step commutation table, helpers, setters and control loop tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <string.h>

/* Inter-component Headers */
#include "bldc_6step_common.h"
#include "motor.h"
#include "unity.h"

/* Intra-component Headers */
#include "hal_mock.h"
#include "test_bldc_6step_common.h"
#include "test_helpers.h"

static struct MotorConfig_t s_config;
static struct Motor_t s_motor;

static void reset_motor(void) {
  test_config_defaults(&s_config);
  memset(&s_motor, 0, sizeof(s_motor));
  s_motor.config = &s_config;
  s_motor.state.dc_voltage = TEST_BUS_VOLTAGE;
  pid_init(&s_motor.control.current, &s_config.current_pid_config);
  pid_init(&s_motor.control.velocity, &s_config.velocity_pid_config);
}

static void test_table_one_high_one_low_per_step(void) {
  for (uint8_t step = 0U; step < NUM_COMMUTATION_STEPS; step++) {
    uint8_t highs = 0U, lows = 0U;
    for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
      uint8_t high = bldc_6step_commutation_table[step][2U * phase];
      uint8_t low = bldc_6step_commutation_table[step][(2U * phase) + 1U];
      TEST_ASSERT_FALSE(high && low); /* Both switches of one leg on is a shoot through */
      highs += high;
      lows += low;
    }
    TEST_ASSERT_EQUAL_UINT8(1U, highs);
    TEST_ASSERT_EQUAL_UINT8(1U, lows);
  }
}

static void test_table_one_switch_moves_per_step(void) {
  /* Even to odd steps keep the high side, odd to even keep the low side, so only one leg changes per edge */
  for (uint8_t step = 0U; step < NUM_COMMUTATION_STEPS; step++) {
    MotorPhase_t high_now, low_now, high_next, low_next;
    _6step_bldc_get_driven_phases(step, &high_now, &low_now);
    _6step_bldc_get_driven_phases((uint8_t)((step + 1U) % NUM_COMMUTATION_STEPS), &high_next, &low_next);
    if ((step % 2U) == 0U) {
      TEST_ASSERT_EQUAL(high_now, high_next);
      TEST_ASSERT_NOT_EQUAL(low_now, low_next);
    } else {
      TEST_ASSERT_EQUAL(low_now, low_next);
      TEST_ASSERT_NOT_EQUAL(high_now, high_next);
    }
  }
}

static void test_driven_phases_match_floating(void) {
  for (uint8_t step = 0U; step < NUM_COMMUTATION_STEPS; step++) {
    MotorPhase_t high, low;
    _6step_bldc_get_driven_phases(step, &high, &low);
    MotorPhase_t floating = _6step_bldc_determine_floating_phase(step);
    TEST_ASSERT_NOT_EQUAL(high, low);
    TEST_ASSERT_NOT_EQUAL(high, floating);
    TEST_ASSERT_NOT_EQUAL(low, floating);
  }
}

static void test_set_phase_outputs(void) {
  /* Step 0 is A high, B low, C floating */
  _6step_bldc_set_phase_outputs(bldc_6step_commutation_table[0], 0.4f);
  uint8_t *states = hal_mock_get_test_gpio_states();
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_PWM, states[MOTOR_PHASE_A]);
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_LOW, states[MOTOR_PHASE_B]);
  TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, states[MOTOR_PHASE_C]);
  TEST_ASSERT_EQUAL_FLOAT(0.4f, hal_mock_get_test_pwm_duty_cycles()[MOTOR_PHASE_A]);
}

static void test_stop_pwm_output(void) {
  _6step_bldc_set_phase_outputs(bldc_6step_commutation_table[0], 0.4f);
  _6step_bldc_stop_pwm_output();
  for (uint8_t phase = 0U; phase < NUM_MOTOR_PHASES; phase++) {
    TEST_ASSERT_EQUAL_UINT8(HAL_MOCK_PHASE_FLOAT, hal_mock_get_test_gpio_states()[phase]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, hal_mock_get_test_pwm_duty_cycles()[phase]);
  }
}

static void test_conducting_current(void) {
  reset_motor();

  /* Step 0 is A high, B low. The old average of +3 and -3 was always 0 */
  s_motor.state.phase_currents[MOTOR_PHASE_A] = 3.0f;
  s_motor.state.phase_currents[MOTOR_PHASE_B] = -3.0f;
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_EXACT, 3.0f, _6step_bldc_get_conducting_current(&s_motor, 0U));

  /* Current flowing back through the bridge reads negative */
  s_motor.state.phase_currents[MOTOR_PHASE_A] = -2.0f;
  s_motor.state.phase_currents[MOTOR_PHASE_B] = 2.0f;
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_EXACT, -2.0f, _6step_bldc_get_conducting_current(&s_motor, 0U));
}

static void test_period_to_velocity(void) {
  /* 1000us per step, 1 pole pair, is (π/3) / 0.001 = 1047.2 rad/s */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1047.2f, _6step_bldc_period_to_velocity(1000U, 1U));
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1047.2f / 4.0f, _6step_bldc_period_to_velocity(1000U, 4U));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, _6step_bldc_period_to_velocity(0U, 1U));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, _6step_bldc_period_to_velocity(1000U, 0U));
}

static void test_setters_reject_null(void) {
  reset_motor();
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, _6step_bldc_set_voltage(NULL, 1.0f));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, _6step_bldc_set_current(NULL, 1.0f));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, _6step_bldc_set_velocity(NULL, 1.0f));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, _6step_bldc_set_position(NULL, 1.0f));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, _6step_bldc_set_torque(NULL, 1.0f));

  s_motor.config = NULL;
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, _6step_bldc_set_voltage(&s_motor, 1.0f));
}

static void test_setters_clamp_both_sides(void) {
  reset_motor();
  _6step_bldc_set_voltage(&s_motor, 100.0f);
  TEST_ASSERT_EQUAL_FLOAT(TEST_MAX_VOLTAGE, s_motor.setpoint.voltage);
  _6step_bldc_set_voltage(&s_motor, -100.0f);
  TEST_ASSERT_EQUAL_FLOAT(-TEST_MAX_VOLTAGE, s_motor.setpoint.voltage);

  _6step_bldc_set_velocity(&s_motor, -5000.0f);
  TEST_ASSERT_EQUAL_FLOAT(-TEST_MAX_VELOCITY, s_motor.setpoint.velocity);
  TEST_ASSERT_EQUAL(CONTROL_MODE_VELOCITY, s_motor.control_mode);
}

static void test_set_torque_converts_to_current(void) {
  reset_motor();
  TEST_ASSERT_EQUAL(MOTOR_OK, _6step_bldc_set_torque(&s_motor, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 1.0f / TEST_TORQUE_CONSTANT, s_motor.setpoint.current);
  TEST_ASSERT_EQUAL(CONTROL_MODE_TORQUE, s_motor.control_mode);

  /* 5 Nm needs 50A, past the 20A limit */
  _6step_bldc_set_torque(&s_motor, 5.0f);
  TEST_ASSERT_EQUAL_FLOAT(TEST_MAX_CURRENT, s_motor.setpoint.current);
}

static void test_set_torque_needs_torque_constant(void) {
  reset_motor();
  s_config.torque_constant = 0.0f;
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, _6step_bldc_set_torque(&s_motor, 1.0f));
}

static void test_mode_change_resets_integrators(void) {
  reset_motor();
  s_motor.control_mode = CONTROL_MODE_CURRENT;
  s_motor.control.current.integral = 3.0f;

  /* Same mode keeps the integral, the loop is still running */
  _6step_bldc_set_current(&s_motor, 1.0f);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, s_motor.control.current.integral);

  /* New mode starts the loops from scratch */
  _6step_bldc_set_voltage(&s_motor, 1.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, s_motor.control.current.integral);
}

static void test_run_control_voltage(void) {
  reset_motor();
  _6step_bldc_set_voltage(&s_motor, 12.0f);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_EXACT, 0.5f, _6step_bldc_run_control(&s_motor, 0.0f, 0.001f));

  /* Asking for more than the bus saturates at full duty */
  _6step_bldc_set_voltage(&s_motor, 40.0f);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, _6step_bldc_run_control(&s_motor, 0.0f, 0.001f));

  /* No bus reading means no duty, never a divide by zero */
  s_motor.state.dc_voltage = 0.0f;
  TEST_ASSERT_EQUAL_FLOAT(0.0f, _6step_bldc_run_control(&s_motor, 0.0f, 0.001f));
}

static void test_run_control_negative_voltage_is_zero_duty(void) {
  /* Direction comes from the step order, the duty itself is never negative */
  reset_motor();
  _6step_bldc_set_voltage(&s_motor, -12.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, _6step_bldc_run_control(&s_motor, 0.0f, 0.001f));
}

static void test_run_control_current_loop(void) {
  reset_motor();
  s_config.current_pid_config = test_pid_p_only(0.1f, -1.0f, 1.0f);
  _6step_bldc_set_current(&s_motor, 5.0f);

  /* 5A of error at kp 0.1 is half duty, above the setpoint the loop backs off to 0 */
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.5f, _6step_bldc_run_control(&s_motor, 0.0f, 0.001f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, _6step_bldc_run_control(&s_motor, 8.0f, 0.001f));
}

static void test_run_control_velocity_loop(void) {
  reset_motor();
  s_config.velocity_pid_config = test_pid_p_only(0.001f, -1.0f, 1.0f);
  _6step_bldc_set_velocity(&s_motor, 300.0f);
  s_motor.state.velocity = 100.0f;
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, 0.2f, _6step_bldc_run_control(&s_motor, 0.0f, 0.001f));
}

static void test_run_control_position_not_implemented(void) {
  reset_motor();
  _6step_bldc_set_position(&s_motor, 1.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, _6step_bldc_run_control(&s_motor, 0.0f, 0.001f));
}

void run_bldc_6step_common_tests(void) {
  RUN_TEST(test_table_one_high_one_low_per_step);
  RUN_TEST(test_table_one_switch_moves_per_step);
  RUN_TEST(test_driven_phases_match_floating);
  RUN_TEST(test_set_phase_outputs);
  RUN_TEST(test_stop_pwm_output);
  RUN_TEST(test_conducting_current);
  RUN_TEST(test_period_to_velocity);
  RUN_TEST(test_setters_reject_null);
  RUN_TEST(test_setters_clamp_both_sides);
  RUN_TEST(test_set_torque_converts_to_current);
  RUN_TEST(test_set_torque_needs_torque_constant);
  RUN_TEST(test_mode_change_resets_integrators);
  RUN_TEST(test_run_control_voltage);
  RUN_TEST(test_run_control_negative_voltage_is_zero_duty);
  RUN_TEST(test_run_control_current_loop);
  RUN_TEST(test_run_control_velocity_loop);
  RUN_TEST(test_run_control_position_not_implemented);
}
