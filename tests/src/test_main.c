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
#include "hal_mock.h"
#include "test_bldc_sensored_driver.h"
#include "test_bldc_sensorless_driver.h"
#include "test_foc_sensored_driver.h"
#include "test_math_utils.h"
#include "test_motor.h"
#include "test_pid.h"
#include "test_pll.h"
#include "test_transforms.h"
#include "unity.h"

/* Intra-component Headers */

/* Setup before each test case */
void setUp() {
  hal_mock_reset();
  bldc_sensorless_driver_test_set_up();
}

/* Cleanup after each test case */
void tearDown() {
  bldc_sensorless_driver_test_tear_down();
}

int main() {
  UNITY_BEGIN();
  run_pid_tests();
  run_math_utils_tests();
  run_transforms_tests();
  run_pll_tests();
  run_motor_tests();
  run_bldc_sensorless_driver_tests();
  run_bldc_sensored_driver_tests();
  run_foc_sensored_driver_tests();
  return UNITY_END();
}
