/*******************************************************************************************************************************
 * @file   bldc_6step_common.c
 *
 * @brief  Source file for the common functions in sensored/sensorless BLDC driver
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stddef.h>

/* Inter-component Headers */
#include "hal.h"
#include "math_utils.h"

/* Intra-component Headers */
#include "bldc_6step_common.h"

/*******************************************************************************************************************************
 * Private Variables
 *******************************************************************************************************************************/

const uint8_t bldc_6step_commutation_table[NUM_COMMUTATION_STEPS][NUM_COMMUTATION_STEPS] = {
  /* High_A, Low_A, High_B, Low_B, High_C, Low_C */
  { 1U, 0U, 0U, 1U, 0U, 0U }, /* Step 1: A-High, B-Low */
  { 1U, 0U, 0U, 0U, 0U, 1U }, /* Step 2: A-High, C-Low */
  { 0U, 0U, 1U, 0U, 0U, 1U }, /* Step 3: B-High, C-Low */
  { 0U, 1U, 1U, 0U, 0U, 0U }, /* Step 4: B-High, A-Low */
  { 0U, 1U, 0U, 0U, 1U, 0U }, /* Step 5: C-High, A-Low */
  { 0U, 0U, 0U, 1U, 1U, 0U }, /* Step 6: C-High, B-Low */
};

/*******************************************************************************************************************************
 * Function Definitions
 *******************************************************************************************************************************/

void _6step_bldc_set_phase_outputs(const uint8_t commutation[NUM_COMMUTATION_STEPS], float pwm_duty) {
  /* Phase A */
  if (commutation[PHASE_A_HIGH_COMMUTATION_IDX] == 1U) {
    hal_pwm_set_duty(MOTOR_PHASE_A, pwm_duty);
  } else if (commutation[PHASE_A_LOW_COMMUTATION_IDX] == 1U) {
    hal_gpio_set_phase_low(MOTOR_PHASE_A);
  } else {
    hal_gpio_set_phase_float(MOTOR_PHASE_A);
  }

  /* Phase B */
  if (commutation[PHASE_B_HIGH_COMMUTATION_IDX] == 1U) {
    hal_pwm_set_duty(MOTOR_PHASE_B, pwm_duty);
  } else if (commutation[PHASE_B_LOW_COMMUTATION_IDX] == 1U) {
    hal_gpio_set_phase_low(MOTOR_PHASE_B);
  } else {
    hal_gpio_set_phase_float(MOTOR_PHASE_B);
  }

  /* Phase C */
  if (commutation[PHASE_C_HIGH_COMMUTATION_IDX] == 1U) {
    hal_pwm_set_duty(MOTOR_PHASE_C, pwm_duty);
  } else if (commutation[PHASE_C_LOW_COMMUTATION_IDX] == 1U) {
    hal_gpio_set_phase_low(MOTOR_PHASE_C);
  } else {
    hal_gpio_set_phase_float(MOTOR_PHASE_C);
  }
}

MotorPhase_t _6step_bldc_determine_floating_phase(uint8_t step) {
  switch (step) {
    case 0U:
      return MOTOR_PHASE_C; /**< A-High, B-Low -> C is floating */
    case 1U:
      return MOTOR_PHASE_B; /**< A-High, C-Low -> B is floating */
    case 2U:
      return MOTOR_PHASE_A; /**< B-High, C-Low -> A is floating */
    case 3U:
      return MOTOR_PHASE_C; /**< B-High, A-Low -> C is floating */
    case 4U:
      return MOTOR_PHASE_B; /**< C-High, A-Low -> B is floating */
    case 5U:
      return MOTOR_PHASE_A; /**< C-High, B-Low -> A is floating */
    default:
      return MOTOR_PHASE_C; /**< Invalid state */
  }
}

void _6step_bldc_get_driven_phases(uint8_t step, MotorPhase_t *high_phase, MotorPhase_t *low_phase) {
  const uint8_t *commutation = bldc_6step_commutation_table[step % NUM_COMMUTATION_STEPS];

  /* Table columns are High_A, Low_A, High_B, Low_B, High_C, Low_C, so phase N owns columns 2N and 2N + 1 */
  for (MotorPhase_t phase = MOTOR_PHASE_A; phase < NUM_MOTOR_PHASES; phase++) {
    if (commutation[2U * phase] == 1U) {
      *high_phase = phase;
    } else if (commutation[(2U * phase) + 1U] == 1U) {
      *low_phase = phase;
    }
  }
}

float _6step_bldc_get_conducting_current(const struct Motor_t *motor, uint8_t step) {
  MotorPhase_t high_phase = MOTOR_PHASE_A;
  MotorPhase_t low_phase = MOTOR_PHASE_B;
  _6step_bldc_get_driven_phases(step, &high_phase, &low_phase);

  return 0.5f * (motor->state.phase_currents[high_phase] - motor->state.phase_currents[low_phase]);
}

float _6step_bldc_period_to_velocity(uint32_t period_us, uint8_t pole_pairs) {
  if (period_us == 0U || pole_pairs == 0U) {
    return 0.0f;
  }

  /* One step is π/3 electrical rad, divide by pole pairs for mechanical */
  return (MATH_PI_OVER_3 * 1000000.0f) / ((float)period_us * (float)pole_pairs);
}

void _6step_bldc_stop_pwm_output(void) {
  hal_pwm_set_duty(MOTOR_PHASE_A, 0.0f);
  hal_pwm_set_duty(MOTOR_PHASE_B, 0.0f);
  hal_pwm_set_duty(MOTOR_PHASE_C, 0.0f);
  hal_gpio_set_phase_float(MOTOR_PHASE_A);
  hal_gpio_set_phase_float(MOTOR_PHASE_B);
  hal_gpio_set_phase_float(MOTOR_PHASE_C);
}

/* Reset the loop integrators when the mode changes, so stale integral from the old mode does not cause a jump */
static void _6step_bldc_set_control_mode(struct Motor_t *motor, ControlMode_t mode) {
  if (motor->control_mode != mode) {
    pid_reset(&motor->control.current);
    pid_reset(&motor->control.velocity);
  }
  motor->control_mode = mode;
}

float _6step_bldc_run_control(struct Motor_t *motor, float conducting_current, float delta_time) {
  float duty = 0.0f;

  switch (motor->control_mode) {
    case CONTROL_MODE_TORQUE:
    case CONTROL_MODE_CURRENT:
      duty = pid_update(&motor->control.current, motor->setpoint.current, conducting_current, delta_time);
      break;
    case CONTROL_MODE_VELOCITY:
      duty = pid_update(&motor->control.velocity, motor->setpoint.velocity, motor->state.velocity, delta_time);
      break;
    case CONTROL_MODE_VOLTAGE:
      /* Duty is the fraction of the bus applied across the two driven phases */
      duty = (motor->state.dc_voltage > 0.0f) ? (motor->setpoint.voltage / motor->state.dc_voltage) : 0.0f;
      break;
    case CONTROL_MODE_POSITION:
      /* TODO: Complete position control */
    default:
      duty = 0.0f;
      break;
  }

  return clamp(duty, 0.0f, 1.0f);
}

MotorError_t _6step_bldc_set_voltage(struct Motor_t *motor, float voltage) {
  if (motor == NULL || motor->config == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.voltage = clamp(voltage, -motor->config->max_voltage, motor->config->max_voltage);
  _6step_bldc_set_control_mode(motor, CONTROL_MODE_VOLTAGE);
  return MOTOR_OK;
}

MotorError_t _6step_bldc_set_current(struct Motor_t *motor, float current) {
  if (motor == NULL || motor->config == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.current = clamp(current, -motor->config->max_current, motor->config->max_current);
  _6step_bldc_set_control_mode(motor, CONTROL_MODE_CURRENT);
  return MOTOR_OK;
}

MotorError_t _6step_bldc_set_velocity(struct Motor_t *motor, float velocity) {
  if (motor == NULL || motor->config == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.velocity = clamp(velocity, -motor->config->max_velocity, motor->config->max_velocity);
  _6step_bldc_set_control_mode(motor, CONTROL_MODE_VELOCITY);
  return MOTOR_OK;
}

MotorError_t _6step_bldc_set_position(struct Motor_t *motor, float position) {
  if (motor == NULL || motor->config == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.position = position;
  _6step_bldc_set_control_mode(motor, CONTROL_MODE_POSITION);
  return MOTOR_OK;
}

MotorError_t _6step_bldc_set_torque(struct Motor_t *motor, float torque) {
  if (motor == NULL || motor->config == NULL || !(motor->config->torque_constant > 0.0f)) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.torque = torque;
  motor->setpoint.current = clamp(torque / motor->config->torque_constant, -motor->config->max_current, motor->config->max_current);
  _6step_bldc_set_control_mode(motor, CONTROL_MODE_TORQUE);
  return MOTOR_OK;
}
