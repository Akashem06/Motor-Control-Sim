/*******************************************************************************************************************************
 * @file   test_motor.c
 *
 * @brief  Source file for shared motor, 6-step helper and field weakening tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <string.h>

/* Inter-component Headers */
#include "bldc_6step_common.h"
#include "foc_field_weakening.h"
#include "math_utils.h"
#include "motor.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_motor.h"

static struct MotorConfig_t s_config;
static struct Motor_t s_motor;

static void reset_motor(void) {
  memset(&s_config, 0, sizeof(s_config));
  memset(&s_motor, 0, sizeof(s_motor));
  s_config.max_current = 10.0f;
  s_config.max_voltage = 24.0f;
  s_motor.config = &s_config;
  s_motor.state.dc_voltage = 24.0f;
}

void test_limits_negative_overcurrent() {
  reset_motor();
  s_motor.state.phase_currents[MOTOR_PHASE_C] = -12.0f;
  TEST_ASSERT_EQUAL(MOTOR_OVERCURRENT_ERROR, motor_check_limits(&s_motor));
}

void test_limits_bus_overvoltage() {
  reset_motor();
  s_motor.state.dc_voltage = 30.0f;
  TEST_ASSERT_EQUAL(MOTOR_OVERVOLTAGE_ERROR, motor_check_limits(&s_motor));
}

void test_limits_ok() {
  reset_motor();
  s_motor.state.phase_currents[MOTOR_PHASE_A] = 5.0f;
  s_motor.state.phase_currents[MOTOR_PHASE_B] = -5.0f;
  TEST_ASSERT_EQUAL(MOTOR_OK, motor_check_limits(&s_motor));
}

void test_6step_conducting_current() {
  reset_motor();

  /* Step 0 is A high, B low. The old average of +3 and -3 was always 0 */
  s_motor.state.phase_currents[MOTOR_PHASE_A] = 3.0f;
  s_motor.state.phase_currents[MOTOR_PHASE_B] = -3.0f;
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, _6step_bldc_get_conducting_current(&s_motor, 0U));
}

void test_6step_driven_phases_match_floating() {
  /* Every step drives two phases and floats the third, never overlapping */
  for (uint8_t step = 0U; step < NUM_COMMUTATION_STEPS; step++) {
    MotorPhase_t high, low;
    _6step_bldc_get_driven_phases(step, &high, &low);
    MotorPhase_t floating = _6step_bldc_determine_floating_phase(step);
    TEST_ASSERT_NOT_EQUAL(high, low);
    TEST_ASSERT_NOT_EQUAL(high, floating);
    TEST_ASSERT_NOT_EQUAL(low, floating);
  }
}

void test_6step_period_to_velocity() {
  /* 1000us per step, 1 pole pair, is (π/3) / 0.001 = 1047.2 rad/s */
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1047.2f, _6step_bldc_period_to_velocity(1000U, 1U));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, _6step_bldc_period_to_velocity(0U, 1U));
}

void test_field_weakening_engages_below_bus_voltage() {
  const struct FieldWeakeningConfig_t config = { .voltage_margin = 0.9f, .id_min = -5.0f, .id_max = 0.0f, .k_fw = 0.1f };
  struct FieldWeakeningState_t state;
  TEST_ASSERT_EQUAL(MOTOR_OK, field_weakening_init(&state, &config));

  /* Limit is 0.9 * 24 / sqrt(3) = 12.47V. 15V is past it, the old 0.9 * 24 = 21.6V limit never weakened here */
  field_weakening_update(&state, 0.0f, 15.0f, 24.0f);
  TEST_ASSERT_TRUE(state.id_ref < 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -0.1f * (15.0f - (0.9f * 24.0f * INV_SQRT3)), state.id_ref);
}

void test_field_weakening_idle_below_limit() {
  const struct FieldWeakeningConfig_t config = { .voltage_margin = 0.9f, .id_min = -5.0f, .id_max = 0.0f, .k_fw = 0.1f };
  struct FieldWeakeningState_t state;
  field_weakening_init(&state, &config);

  field_weakening_update(&state, 0.0f, 5.0f, 24.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, state.id_ref);
}

void run_motor_tests() {
  RUN_TEST(test_limits_negative_overcurrent);
  RUN_TEST(test_limits_bus_overvoltage);
  RUN_TEST(test_limits_ok);
  RUN_TEST(test_6step_conducting_current);
  RUN_TEST(test_6step_driven_phases_match_floating);
  RUN_TEST(test_6step_period_to_velocity);
  RUN_TEST(test_field_weakening_engages_below_bus_voltage);
  RUN_TEST(test_field_weakening_idle_below_limit);
}
