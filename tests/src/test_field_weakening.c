/*******************************************************************************************************************************
 * @file   test_field_weakening.c
 *
 * @brief  Source file for field weakening tests
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <string.h>

/* Inter-component Headers */
#include "foc_field_weakening.h"
#include "math_utils.h"
#include "unity.h"

/* Intra-component Headers */
#include "test_field_weakening.h"
#include "test_helpers.h"

static const struct FieldWeakeningConfig_t s_config = { .voltage_margin = 0.9f, .id_min = -5.0f, .id_max = 0.0f, .k_fw = 0.1f };

static void test_field_weakening_engages_below_bus_voltage(void) {
  struct FieldWeakeningState_t state;
  TEST_ASSERT_EQUAL(MOTOR_OK, field_weakening_init(&state, &s_config));

  /* Limit is 0.9 * 24 / sqrt(3) = 12.47V. 15V is past it, the old 0.9 * 24 = 21.6V limit never weakened here */
  field_weakening_update(&state, 0.0f, 15.0f, TEST_BUS_VOLTAGE);
  TEST_ASSERT_TRUE(state.id_ref < 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(TEST_TOL_TIGHT, -0.1f * (15.0f - (0.9f * TEST_BUS_VOLTAGE * INV_SQRT3)), state.id_ref);
}

static void test_field_weakening_idle_below_limit(void) {
  struct FieldWeakeningState_t state;
  field_weakening_init(&state, &s_config);

  field_weakening_update(&state, 0.0f, 5.0f, TEST_BUS_VOLTAGE);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.id_ref);
}

static void test_field_weakening_uses_vector_magnitude(void) {
  /* 9V on each axis is 12.7V total, past the 12.47V limit even though each axis alone is under it */
  struct FieldWeakeningState_t state;
  field_weakening_init(&state, &s_config);

  field_weakening_update(&state, 9.0f, 9.0f, TEST_BUS_VOLTAGE);
  TEST_ASSERT_TRUE(state.id_ref < 0.0f);
}

static void test_field_weakening_saturates_at_id_min(void) {
  struct FieldWeakeningState_t state;
  field_weakening_init(&state, &s_config);

  for (int i = 0; i < 1000; i++) {
    field_weakening_update(&state, 0.0f, TEST_BUS_VOLTAGE, TEST_BUS_VOLTAGE);
    TEST_ASSERT_TRUE(state.id_ref >= s_config.id_min);
  }
  TEST_ASSERT_EQUAL_FLOAT(s_config.id_min, state.id_ref);
}

static void test_field_weakening_recovers(void) {
  struct FieldWeakeningState_t state;
  field_weakening_init(&state, &s_config);

  for (int i = 0; i < 100; i++) {
    field_weakening_update(&state, 0.0f, TEST_BUS_VOLTAGE, TEST_BUS_VOLTAGE);
  }
  TEST_ASSERT_TRUE(state.id_ref < 0.0f);

  /* With headroom back the integrator walks id_ref up to id_max and stops there */
  for (int i = 0; i < 1000; i++) {
    field_weakening_update(&state, 0.0f, 1.0f, TEST_BUS_VOLTAGE);
    TEST_ASSERT_TRUE(state.id_ref <= s_config.id_max);
  }
  TEST_ASSERT_EQUAL_FLOAT(s_config.id_max, state.id_ref);
}

static void test_field_weakening_rejects_bad_args(void) {
  struct FieldWeakeningState_t state;
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, field_weakening_init(NULL, &s_config));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, field_weakening_init(&state, NULL));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, field_weakening_update(NULL, 0.0f, 0.0f, TEST_BUS_VOLTAGE));

  memset(&state, 0, sizeof(state));
  TEST_ASSERT_EQUAL(MOTOR_INVALID_ARGS, field_weakening_update(&state, 0.0f, 0.0f, TEST_BUS_VOLTAGE));
}

void run_field_weakening_tests(void) {
  RUN_TEST(test_field_weakening_engages_below_bus_voltage);
  RUN_TEST(test_field_weakening_idle_below_limit);
  RUN_TEST(test_field_weakening_uses_vector_magnitude);
  RUN_TEST(test_field_weakening_saturates_at_id_min);
  RUN_TEST(test_field_weakening_recovers);
  RUN_TEST(test_field_weakening_rejects_bad_args);
}
