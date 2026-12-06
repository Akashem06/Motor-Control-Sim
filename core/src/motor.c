/*******************************************************************************************************************************
 * @file   motor.c
 *
 * @brief  Source file for the main motor control loop
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
#include <stddef.h>

/* Inter-component Headers */
#include "math_utils.h"

/* Intra-component Headers */
#include "motor.h"

MotorError_t motor_run(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  MotorError_t err;

  err = motor->driver.update_state(motor);
  if (err != MOTOR_OK) {
    return err;
  }

  err = motor->driver.commutate(motor);
  if (err != MOTOR_OK) {
    return err;
  }

  err = motor->driver.update_pwm(motor);
  if (err != MOTOR_OK) {
    return err;
  }

  return MOTOR_OK;
}

MotorError_t motor_check_limits(const struct Motor_t *motor) {
  if (motor == NULL || motor->config == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  if (motor->state.dc_voltage > motor->config->max_voltage) {
    return MOTOR_OVERVOLTAGE_ERROR;
  }

  for (MotorPhase_t phase = MOTOR_PHASE_A; phase < NUM_MOTOR_PHASES; phase++) {
    if (fabsf(motor->state.phase_currents[phase]) > motor->config->max_current) {
      return MOTOR_OVERCURRENT_ERROR;
    }
  }

  return MOTOR_OK;
}

float motor_update_delta_time(struct Motor_t *motor) {
  uint32_t current_time = hal_get_micros();

  /* Unsigned subtraction handles the 32-bit microsecond rollover (~71 minutes) */
  float delta_time = (float)(current_time - motor->state.last_update_time) / 1000000.0f;
  motor->state.last_update_time = current_time;

  return delta_time;
}
