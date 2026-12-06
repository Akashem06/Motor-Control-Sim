/*******************************************************************************************************************************
 * @file   bldc_6step_sensored.c
 *
 * @brief  Source file for the sensored BLDC driver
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
#include "bldc_6step_sensored.h"

/*******************************************************************************************************************************
 * Private Variables
 *******************************************************************************************************************************/

static struct BLDC6StepSensoredData_t s_6step_sensored_data = { 0U };

/*******************************************************************************************************************************
 * Helper Functions
 *******************************************************************************************************************************/

static uint8_t _6step_sensored_hall_state_to_commutation_index(uint8_t hall_state, bool direction) {
  uint8_t forward_step;

  /*
   * Forward rotation commutation table mapping
   * Hall state is read as 0bHallA_MSB HallB_MID HallC_LSB
   * Commutation steps refer to 0-based indices in the 'bldc_6step_commutation_table'
   */
  switch (hall_state) {
    case 0b011U:
      forward_step = 0U; /* A-High, B-Low (C-Float) */
      break;
    case 0b001U:
      forward_step = 1U; /* A-High, C-Low (B-Float) */
      break;
    case 0b101U:
      forward_step = 2U; /* B-High, C-Low (A-Float) */
      break;
    case 0b100U:
      forward_step = 3U; /* B-High, A-Low (C-Float) */
      break;
    case 0b110U:
      forward_step = 4U; /* C-High, A-Low (B-Float) */
      break;
    case 0b010U:
      forward_step = 5U; /* C-High, B-Low (A-Float) */
      break;
    default:
      return 0xFFU; /* 000 and 111 mean a disconnected or shorted sensor */
  }

  /* Reverse torque at the same rotor position is the opposite vector, 3 steps (180 electrical degrees) away */
  return direction ? forward_step : (uint8_t)((forward_step + 3U) % NUM_COMMUTATION_STEPS);
}

static MotorError_t _6step_sensored_startup_sequence(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensoredData_t *bldc_data = (struct BLDC6StepSensoredData_t *)motor->private_data;

  /* Halls give the rotor sector directly, so no alignment is needed */
  uint8_t current_hall_state = hal_gpio_get_hall_state();
  uint8_t initial_step = _6step_sensored_hall_state_to_commutation_index(current_hall_state, bldc_data->direction);

  if (initial_step == 0xFFU) {
    bldc_data->mode = MOTOR_MODE_ERROR;
    return MOTOR_INIT_ERROR;
  }

  bldc_data->step = initial_step;
  bldc_data->last_hall_state = current_hall_state;
  bldc_data->last_commutation_time = hal_get_micros();
  bldc_data->mode = MOTOR_MODE_RUNNING;

  /* Start with outputs off, the first update_pwm applies the duty from the control loop */
  _6step_bldc_stop_pwm_output();
  return MOTOR_OK;
}

/*******************************************************************************************************************************
 * Interface Functions
 *******************************************************************************************************************************/

static MotorError_t _6step_sensored_init(struct Motor_t *motor, struct MotorConfig_t *config) {
  if (motor == NULL || config == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  motor->config = config;
  motor->private_data = &s_6step_sensored_data;
  motor->control_mode = config->control_mode;

  s_6step_sensored_data.step = 0U;
  s_6step_sensored_data.direction = true;
  s_6step_sensored_data.pwm_duty = 0.0f;
  s_6step_sensored_data.last_hall_state = 0U;
  s_6step_sensored_data.last_commutation_time = 0U;
  s_6step_sensored_data.commutation_period = 0U;
  s_6step_sensored_data.estimated_speed = 0.0f;
  s_6step_sensored_data.mode = MOTOR_MODE_IDLE;

  /* Initialize PID */
  pid_init(&motor->control.current, &motor->config->current_pid_config);
  pid_init(&motor->control.velocity, &motor->config->velocity_pid_config);

  /* Initialize hardware */
  if (!hal_pwm_init(&config->pwm_config) || !hal_adc_init(&config->adc_config) || !hal_gpio_init() || !hal_gpio_init_hall_sensors()) {
    s_6step_sensored_data.mode = MOTOR_MODE_ERROR;
    return MOTOR_INIT_ERROR;
  }

  MotorError_t startup_res = _6step_sensored_startup_sequence(motor);
  if (startup_res != MOTOR_OK) {
    return startup_res;
  }

  motor->state.last_update_time = hal_get_micros();
  motor->state.is_initialized = true;

  return MOTOR_OK;
}

static MotorError_t _6step_sensored_deinit(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensoredData_t *bldc_data = (struct BLDC6StepSensoredData_t *)motor->private_data;

  _6step_bldc_stop_pwm_output();

  motor->state.is_initialized = false;
  bldc_data->mode = MOTOR_MODE_STOPPED;
  return MOTOR_OK;
}

static MotorError_t _6step_sensored_update_state(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensoredData_t *bldc_data = (struct BLDC6StepSensoredData_t *)motor->private_data;

  if (bldc_data->mode == MOTOR_MODE_STOPPED || bldc_data->mode == MOTOR_MODE_ERROR) {
    bldc_data->pwm_duty = 0.0f;
    _6step_bldc_stop_pwm_output();
    return MOTOR_OK;
  }

  /* This shall block the running thread until conversion is completed */
  hal_adc_start_conversion();

  hal_adc_get_phase_voltages(motor->state.phase_voltages);
  hal_adc_get_phase_currents(motor->state.phase_currents);
  motor->state.temperature = hal_adc_get_temperature();
  motor->state.dc_voltage = hal_adc_get_dc_voltage();

  float delta_time = motor_update_delta_time(motor);

  MotorError_t limit_res = motor_check_limits(motor);
  if (limit_res != MOTOR_OK) {
    bldc_data->mode = MOTOR_MODE_ERROR;
    return limit_res;
  }

  /* No hall edge for a long time means the rotor stopped, otherwise the last speed would stay stale */
  if ((motor->state.last_update_time - bldc_data->last_commutation_time) > SPEED_TIMEOUT_US) {
    bldc_data->estimated_speed = 0.0f;
  }
  motor->state.velocity = bldc_data->estimated_speed;

  float conducting_current = _6step_bldc_get_conducting_current(motor, bldc_data->step);
  bldc_data->pwm_duty = _6step_bldc_run_control(motor, conducting_current, delta_time);

  return MOTOR_OK;
}

static MotorError_t _6step_sensored_commutate(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensoredData_t *bldc_data = (struct BLDC6StepSensoredData_t *)motor->private_data;

  if (bldc_data->mode != MOTOR_MODE_RUNNING) {
    _6step_bldc_stop_pwm_output();
    return MOTOR_OK;
  }

  /* Hall edges are only consumed here, so this is the single owner of last_hall_state */
  uint8_t current_hall_state = hal_gpio_get_hall_state();
  if (current_hall_state == bldc_data->last_hall_state) {
    return MOTOR_OK;
  }

  uint8_t next_step = _6step_sensored_hall_state_to_commutation_index(current_hall_state, bldc_data->direction);
  if (next_step == 0xFFU) {
    bldc_data->mode = MOTOR_MODE_ERROR;
    return MOTOR_HAL_ERROR;
  }

  /* Each hall edge is 60 electrical degrees, the time between edges gives the speed */
  uint32_t current_time = hal_get_micros();
  bldc_data->commutation_period = current_time - bldc_data->last_commutation_time;
  float speed = _6step_bldc_period_to_velocity(bldc_data->commutation_period, motor->config->pole_pairs);
  bldc_data->estimated_speed = bldc_data->direction ? speed : -speed;

  bldc_data->step = next_step;
  bldc_data->last_hall_state = current_hall_state;
  bldc_data->last_commutation_time = current_time;

  _6step_bldc_set_phase_outputs(bldc_6step_commutation_table[bldc_data->step], bldc_data->pwm_duty);
  return MOTOR_OK;
}

static MotorError_t _6step_sensored_update_pwm(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensoredData_t *bldc_data = (struct BLDC6StepSensoredData_t *)motor->private_data;

  if (bldc_data->mode != MOTOR_MODE_RUNNING) {
    _6step_bldc_stop_pwm_output();
    return MOTOR_OK;
  }

  _6step_bldc_set_phase_outputs(bldc_6step_commutation_table[bldc_data->step], bldc_data->pwm_duty);
  return MOTOR_OK;
}

/*******************************************************************************************************************************
 * Global Driver Implementation
 *******************************************************************************************************************************/

void bldc_6step_sensored_create_driver(struct Motor_t *motor) {
  if (motor != NULL) {
    motor->driver.init = _6step_sensored_init;
    motor->driver.deinit = _6step_sensored_deinit;
    motor->driver.update_state = _6step_sensored_update_state;
    motor->driver.commutate = _6step_sensored_commutate;
    motor->driver.update_pwm = _6step_sensored_update_pwm;
    motor->driver.set_voltage = _6step_bldc_set_voltage;
    motor->driver.set_current = _6step_bldc_set_current;
    motor->driver.set_velocity = _6step_bldc_set_velocity;
    motor->driver.set_position = _6step_bldc_set_position;
    motor->driver.set_torque = _6step_bldc_set_torque;
  }
}
