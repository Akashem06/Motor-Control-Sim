/*******************************************************************************************************************************
 * @file   foc_sensored.c
 *
 * @brief  Source file for the sensored FOC driver
 *
 * @date   2025-06-19
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stddef.h>

/* Inter-component Headers */
#include "hal.h"
#include "math_utils.h"
#include "svpwm.h"
#include "transform_utils.h"

/* Intra-component Headers */
#include "foc_sensored.h"

/*******************************************************************************************************************************
 * Private Data Structure
 *******************************************************************************************************************************/

static struct FOCSensoredData_t s_foc_data = {
  .current_d_pid_config = {
    .kp                   = FOC_PID_DEFAULT_D_KP,
    .ki                   = FOC_PID_DEFAULT_D_KI,
    .kd                   = FOC_PID_DEFAULT_D_KD,
    .output_max           = FOC_PID_DEFAULT_D_OUTPUT_MAX,
    .output_min           = FOC_PID_DEFAULT_D_OUTPUT_MIN,
    .derivative_ema_alpha = FOC_PID_DEFAULT_D_DERIV_EMA_ALPHA,
  },

  .current_q_pid_config = {
    .kp                   = FOC_PID_DEFAULT_Q_KP,
    .ki                   = FOC_PID_DEFAULT_Q_KI,
    .kd                   = FOC_PID_DEFAULT_Q_KD,
    .output_max           = FOC_PID_DEFAULT_Q_OUTPUT_MAX,
    .output_min           = FOC_PID_DEFAULT_Q_OUTPUT_MIN,
    .derivative_ema_alpha = FOC_PID_DEFAULT_Q_DERIV_EMA_ALPHA,
  },

  .field_weakening_config = {
    .id_max = 0.0f,
    .id_min = -2.0f,
    .k_fw = 0.01f,
    .voltage_margin = 0.9f,
  }
};

/*******************************************************************************************************************************
 * Helper Functions
 *******************************************************************************************************************************/

static void _foc_outputs_off(void) {
  hal_pwm_set_duty(MOTOR_PHASE_A, 0.0f);
  hal_pwm_set_duty(MOTOR_PHASE_B, 0.0f);
  hal_pwm_set_duty(MOTOR_PHASE_C, 0.0f);
  hal_gpio_set_phase_float(MOTOR_PHASE_A);
  hal_gpio_set_phase_float(MOTOR_PHASE_B);
  hal_gpio_set_phase_float(MOTOR_PHASE_C);
}

/* Reset the loop integrators when the mode changes, so stale integral from the old mode does not cause a jump */
static void _foc_set_control_mode(struct Motor_t *motor, ControlMode_t mode) {
  struct FOCSensoredData_t *foc_data = (struct FOCSensoredData_t *)motor->private_data;

  if (motor->control_mode != mode && foc_data != NULL) {
    pid_reset(&motor->control.velocity);
    pid_reset(&motor->control.position);
    pid_reset(&foc_data->current_d);
    pid_reset(&foc_data->current_q);
  }

  motor->control_mode = mode;
}

/* Run the outer loops for the active mode, producing the q-axis current reference */
static float _foc_outer_loops(struct Motor_t *motor, float delta_time) {
  float iq_ref = 0.0f;

  switch (motor->control_mode) {
    case CONTROL_MODE_TORQUE:
      iq_ref = (motor->config->torque_constant > 0.0f) ? (motor->setpoint.torque / motor->config->torque_constant) : 0.0f;
      break;

    case CONTROL_MODE_CURRENT:
      iq_ref = motor->setpoint.current;
      break;

    case CONTROL_MODE_POSITION:
      /* Position loop feeds the velocity loop, which feeds the current loop */
      motor->setpoint.velocity = pid_update(&motor->control.position, motor->setpoint.position, motor->state.position, delta_time);
      motor->setpoint.velocity = clamp(motor->setpoint.velocity, -motor->config->max_velocity, motor->config->max_velocity);
      iq_ref = pid_update(&motor->control.velocity, motor->setpoint.velocity, motor->state.velocity, delta_time);
      break;

    case CONTROL_MODE_VELOCITY:
      iq_ref = pid_update(&motor->control.velocity, motor->setpoint.velocity, motor->state.velocity, delta_time);
      break;

    default:
      break;
  }

  return clamp(iq_ref, -motor->config->max_current, motor->config->max_current);
}

/*******************************************************************************************************************************
 * Interface Functions
 *******************************************************************************************************************************/

static MotorError_t foc_sensored_init(struct Motor_t *motor, struct MotorConfig_t *config) {
  if (motor == NULL || config == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  motor->config = config;
  motor->private_data = &s_foc_data;
  motor->control_mode = config->control_mode;

  /* Initialize pid controllers */
  pid_init(&motor->control.current, &motor->config->current_pid_config);
  pid_init(&motor->control.velocity, &motor->config->velocity_pid_config);
  pid_init(&motor->control.position, &motor->config->position_pid_config);

  pid_init(&s_foc_data.current_d, &s_foc_data.current_d_pid_config);
  pid_init(&s_foc_data.current_q, &s_foc_data.current_q_pid_config);

  field_weakening_init(&s_foc_data.field_weakening_state, &s_foc_data.field_weakening_config);

  s_foc_data.vd = 0.0f;
  s_foc_data.vq = 0.0f;
  s_foc_data.v_alpha = 0.0f;
  s_foc_data.v_beta = 0.0f;

  if (!hal_pwm_init(&config->pwm_config) || !hal_adc_init(&config->adc_config) || !hal_gpio_init() || !hal_encoder_init()) {
    s_foc_data.mode = MOTOR_MODE_ERROR;
    return MOTOR_INIT_ERROR;
  }

  /* Absolute encoder, so no alignment or open-loop startup is needed */
  s_foc_data.mode = MOTOR_MODE_RUNNING;
  motor->state.last_update_time = hal_get_micros();
  motor->state.is_initialized = true;
  return MOTOR_OK;
}

static MotorError_t foc_sensored_deinit(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct FOCSensoredData_t *foc_data = (struct FOCSensoredData_t *)motor->private_data;

  _foc_outputs_off();

  foc_data->mode = MOTOR_MODE_STOPPED;
  motor->state.is_initialized = false;
  return MOTOR_OK;
}

static MotorError_t foc_sensored_update_state(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct FOCSensoredData_t *foc_data = (struct FOCSensoredData_t *)motor->private_data;

  hal_adc_start_conversion();
  hal_adc_get_phase_voltages(motor->state.phase_voltages);
  hal_adc_get_phase_currents(motor->state.phase_currents);
  motor->state.temperature = hal_adc_get_temperature();
  motor->state.dc_voltage = hal_adc_get_dc_voltage();

  motor->state.position = hal_encoder_get_position();
  motor->state.velocity = hal_encoder_get_velocity();

  MotorError_t limit_res = motor_check_limits(motor);
  if (limit_res != MOTOR_OK) {
    foc_data->mode = MOTOR_MODE_ERROR;
    return limit_res;
  }

  return MOTOR_OK;
}

static MotorError_t foc_sensored_commutate(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct FOCSensoredData_t *foc_data = (struct FOCSensoredData_t *)motor->private_data;

  float delta_time = motor_update_delta_time(motor);

  if (foc_data->mode != MOTOR_MODE_RUNNING) {
    return MOTOR_OK;
  }

  /* Step 1, rotor electrical angle from the mechanical encoder angle */
  foc_data->electrical_angle = mech_to_elec_angle(motor->state.position, motor->config->pole_pairs);

  /* Step 2, Clarke and Park transforms bring the phase currents into the rotor frame */
  float i_alpha, i_beta;
  clarke_transform_2phase(motor->state.phase_currents[MOTOR_PHASE_A], motor->state.phase_currents[MOTOR_PHASE_B], &i_alpha, &i_beta);
  park_transform(i_alpha, i_beta, foc_data->electrical_angle, &foc_data->id, &foc_data->iq);

  /* Step 3, current references. Voltage mode bypasses the current loops */
  if (motor->control_mode == CONTROL_MODE_VOLTAGE) {
    /* Vq produces torque, a pure Vd only pulls the rotor into alignment */
    foc_data->vd = 0.0f;
    foc_data->vq = motor->setpoint.voltage;
  } else {
    float iq_ref = _foc_outer_loops(motor, delta_time);
    float id_ref = 0.0f;

    /* Field weakening only when chasing speed or torque, current mode keeps Id at 0 */
    if (motor->control_mode != CONTROL_MODE_CURRENT) {
      field_weakening_update(&foc_data->field_weakening_state, foc_data->vd, foc_data->vq, motor->state.dc_voltage);
      id_ref = foc_data->field_weakening_state.id_ref;
    }

    /* Step 4, d/q current PI loops produce the voltage commands */
    foc_data->vd = pid_update(&foc_data->current_d, id_ref, foc_data->id, delta_time);
    foc_data->vq = pid_update(&foc_data->current_q, iq_ref, foc_data->iq, delta_time);
  }

  /* Step 5, inverse Park back to the stationary frame for the modulator */
  inverse_park_transform(foc_data->vd, foc_data->vq, foc_data->electrical_angle, &foc_data->v_alpha, &foc_data->v_beta);
  return MOTOR_OK;
}

static MotorError_t foc_sensored_update_pwm(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct FOCSensoredData_t *foc_data = (struct FOCSensoredData_t *)motor->private_data;

  if (foc_data->mode != MOTOR_MODE_RUNNING) {
    _foc_outputs_off();
    return MOTOR_OK;
  }

  /* Step 6, space vector modulation of the αβ voltage vector against the measured bus */
  float duty_a, duty_b, duty_c;
  if (svpwm_generate_alpha_beta(foc_data->v_alpha, foc_data->v_beta, motor->state.dc_voltage, &duty_a, &duty_b, &duty_c) != UTILS_OK) {
    foc_data->mode = MOTOR_MODE_ERROR;
    _foc_outputs_off();
    return MOTOR_INTERNAL_ERROR;
  }

  hal_pwm_set_duties(duty_a, duty_b, duty_c);
  return MOTOR_OK;
}

static MotorError_t foc_sensored_set_voltage(struct Motor_t *motor, float voltage) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.voltage = clamp(voltage, -motor->config->max_voltage, motor->config->max_voltage);
  _foc_set_control_mode(motor, CONTROL_MODE_VOLTAGE);
  return MOTOR_OK;
}

static MotorError_t foc_sensored_set_current(struct Motor_t *motor, float current) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.current = clamp(current, -motor->config->max_current, motor->config->max_current);
  _foc_set_control_mode(motor, CONTROL_MODE_CURRENT);
  return MOTOR_OK;
}

static MotorError_t foc_sensored_set_velocity(struct Motor_t *motor, float velocity) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.velocity = clamp(velocity, -motor->config->max_velocity, motor->config->max_velocity);
  _foc_set_control_mode(motor, CONTROL_MODE_VELOCITY);
  return MOTOR_OK;
}

static MotorError_t foc_sensored_set_position(struct Motor_t *motor, float position) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.position = position;
  _foc_set_control_mode(motor, CONTROL_MODE_POSITION);
  return MOTOR_OK;
}

static MotorError_t foc_sensored_set_torque(struct Motor_t *motor, float torque) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }
  motor->setpoint.torque = torque;
  _foc_set_control_mode(motor, CONTROL_MODE_TORQUE);
  return MOTOR_OK;
}

/*******************************************************************************************************************************
 * Global Driver Registration
 *******************************************************************************************************************************/

void foc_sensored_create_driver(struct Motor_t *motor) {
  if (motor != NULL) {
    motor->driver.init = foc_sensored_init;
    motor->driver.deinit = foc_sensored_deinit;
    motor->driver.update_state = foc_sensored_update_state;
    motor->driver.commutate = foc_sensored_commutate;
    motor->driver.update_pwm = foc_sensored_update_pwm;
    motor->driver.set_voltage = foc_sensored_set_voltage;
    motor->driver.set_current = foc_sensored_set_current;
    motor->driver.set_velocity = foc_sensored_set_velocity;
    motor->driver.set_position = foc_sensored_set_position;
    motor->driver.set_torque = foc_sensored_set_torque;
  }
}
