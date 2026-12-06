/*******************************************************************************************************************************
 * @file   test_main.c
 *
 * @brief  Source file for all unit tests
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */

/* Inter-component Headers */
#include "unity.h"

/* Intra-component Headers */
#include "hal_mock.h"
#include "test_bldc_6step_common.h"
#include "test_bldc_sensored_driver.h"
#include "test_bldc_sensorless_driver.h"
#include "test_field_weakening.h"
#include "test_foc_sensored_driver.h"
#include "test_math_utils.h"
#include "test_motor.h"
#include "test_observer.h"
#include "test_pid.h"
#include "test_pll.h"
#include "test_svpwm.h"
#include "test_transforms.h"

/* Every test starts from a fresh mock, time at 1000us, 24V bus, halls at 011 */
void setUp(void) {
  hal_mock_reset();
}

void tearDown(void) {}

int main(void) {
  UNITY_BEGIN();

  /* Utilities, no HAL */
  run_math_utils_tests();
  run_pid_tests();
  run_transforms_tests();
  run_svpwm_tests();
  run_pll_tests();

  /* Core and FOC building blocks */
  run_motor_tests();
  run_field_weakening_tests();
  run_observer_tests();

  /* Drivers against the HAL mock */
  run_bldc_6step_common_tests();
  run_bldc_sensored_driver_tests();
  run_bldc_sensorless_driver_tests();
  run_foc_sensored_driver_tests();

  return UNITY_END();
}
