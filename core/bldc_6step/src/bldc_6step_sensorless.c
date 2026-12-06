/*******************************************************************************************************************************
 * @file   bldc_6step_sensorless.c
 *
 * @brief  Source file for the sensorless BLDC driver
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
#include "bldc_6step_sensorless.h"

/*******************************************************************************************************************************
 * Private Defines
 *******************************************************************************************************************************/

#define MIN_COMMUTATION_PERIOD_US 10U    /**< Minimum time between commutations (100kHz max) */
#define MAX_COMMUTATION_PERIOD_US 50000U /**< No zero crossing for this long means sync is lost (20Hz min) */
#define ZERO_CROSSING_HYSTERESIS 0.5f    /**< Hysteresis value for zero crossing in Volts(V) */
#define BLANKING_DIVISOR 4U              /**< Ignore zero crossings for period / 4 after commutation, while the demagnetization spike decays */

/*******************************************************************************************************************************
 * Private Variables
 *******************************************************************************************************************************/

static struct BLDC6StepSensorlessData_t s_6step_sensorless_data = { 0U };

static const float s_startup_acceleration_lookup[DEFAULT_STARTUP_STEPS] = {
  1.0000f, /**< powf(0.8, 0) */
  0.8000f, /**< powf(0.8, 1) */
  0.6400f, /**< powf(0.8, 2) */
  0.5120f, /**< powf(0.8, 3) */
  0.4096f, /**< powf(0.8, 4) */
  0.3277f, /**< powf(0.8, 5) */
  0.2621f, /**< powf(0.8, 6) */
  0.2097f, /**< powf(0.8, 7) */
  0.1678f, /**< powf(0.8, 8) */
  0.1342f, /**< powf(0.8, 9) */
  0.1074f, /**< powf(0.8, 10) */
  0.0859f  /**< powf(0.8, 11) */
};

/*******************************************************************************************************************************
 * Helper Functions
 *******************************************************************************************************************************/

static bool _6step_sensorless_has_zero_crossed(float bemf_value, float threshold, ZeroCrossingState_t zc_state) {
  /* Rising edge must pass above the threshold, falling edge below its negative, so noise near 0 does not trigger */
  if (zc_state == ZC_STATE_RISING && bemf_value > (threshold + ZERO_CROSSING_HYSTERESIS)) {
    return true;
  } else if (zc_state == ZC_STATE_FALLING && bemf_value < -(threshold + ZERO_CROSSING_HYSTERESIS)) {
    return true;
  }
  return false;
}

static ZeroCrossingState_t _6step_sensorless_expected_edge(uint8_t step, bool direction) {
  /*
   * Forward through AB, AC, BC, BA, CA, CB the floating phase BEMF goes C falling, B rising, A falling, C rising, B falling, A rising
   * So even steps fall and odd steps rise. Spinning backwards flips every edge
   */
  bool rising = ((step % 2U) == 1U);
  if (!direction) {
    rising = !rising;
  }
  return rising ? ZC_STATE_RISING : ZC_STATE_FALLING;
}

static uint8_t _6step_sensorless_next_step(uint8_t step, bool direction) {
  return (uint8_t)((step + (direction ? 1U : (NUM_COMMUTATION_STEPS - 1U))) % NUM_COMMUTATION_STEPS);
}

/* Apply a new commutation step and reset the zero crossing tracking for the new floating phase */
static void _6step_sensorless_apply_step(struct BLDC6StepSensorlessData_t *bldc_data, uint8_t step, uint32_t now) {
  bldc_data->step = step;
  bldc_data->zc_state = _6step_sensorless_expected_edge(step, bldc_data->direction);
  bldc_data->last_commutation_time = now;
  bldc_data->commutation_pending = false;
  bldc_data->bemf_filter_seeded = false;
  _6step_bldc_set_phase_outputs(bldc_6step_commutation_table[step], bldc_data->pwm_duty);
}

static uint32_t _6step_sensorless_calculate_startup_period(uint8_t step) {
  if (step >= DEFAULT_STARTUP_STEPS) {
    return STARTUP_MIN_PERIOD_US;
  }

  /* Exponential decrease of the period (faster acceleration), floored at the fastest startup period */
  uint32_t period = (uint32_t)(STARTUP_MIN_PERIOD_US * s_startup_acceleration_lookup[step]);
  return (period < STARTUP_MAX_PERIOD_US) ? STARTUP_MAX_PERIOD_US : period;
}

static float _6step_sensorless_calculate_startup_duty(uint8_t step) {
  return clamp(DEFAULT_STARTUP_DUTY + (step * STARTUP_DUTY_INCREMENT_PER_STEP), 0.0f, 1.0f);
}

static MotorError_t _6step_sensorless_startup_sequence(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensorlessData_t *bldc_data = (struct BLDC6StepSensorlessData_t *)motor->private_data;

  /* Step 1, hold one vector so the rotor settles at a known position */
  bldc_data->mode = MOTOR_MODE_ALIGNING;
  bldc_data->pwm_duty = DEFAULT_STARTUP_DUTY;
  _6step_sensorless_apply_step(bldc_data, 0U, hal_get_micros());
  hal_delay_ms(DEFAULT_ALIGNMENT_TIME_MS);

  /* Step 2, open-loop acceleration. BEMF is too small to detect, so the speed is whatever we force */
  bldc_data->mode = MOTOR_MODE_OPEN_LOOP;
  uint32_t commutation_period = STARTUP_MIN_PERIOD_US;
  for (uint8_t i = 0U; i < DEFAULT_STARTUP_STEPS; i++) {
    commutation_period = _6step_sensorless_calculate_startup_period(i);
    bldc_data->pwm_duty = _6step_sensorless_calculate_startup_duty(i);

    _6step_sensorless_apply_step(bldc_data, _6step_sensorless_next_step(bldc_data->step, bldc_data->direction), hal_get_micros());
    hal_delay_us(commutation_period);
  }

  /* Step 3, hand over to zero crossing detection, seeded with the last forced period */
  bldc_data->mode = MOTOR_MODE_TRANSITION;
  uint32_t now = hal_get_micros();
  bldc_data->commutation_period = commutation_period;
  bldc_data->last_zc_time = now - (commutation_period / 2U);
  bldc_data->estimated_speed = _6step_bldc_period_to_velocity(commutation_period, motor->config->pole_pairs);
  _6step_sensorless_apply_step(bldc_data, _6step_sensorless_next_step(bldc_data->step, bldc_data->direction), now);

  if (bldc_data->estimated_speed < motor->config->min_startup_speed) {
    bldc_data->mode = MOTOR_MODE_ERROR;
    _6step_bldc_stop_pwm_output();
    return MOTOR_INIT_ERROR;
  }

  bldc_data->mode = MOTOR_MODE_RUNNING;
  return MOTOR_OK;
}

/*******************************************************************************************************************************
 * Interface Functions
 *******************************************************************************************************************************/

static MotorError_t _6step_sensorless_init(struct Motor_t *motor, struct MotorConfig_t *config) {
  if (motor == NULL || config == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  motor->config = config;
  motor->private_data = &s_6step_sensorless_data;
  motor->control_mode = config->control_mode;

  s_6step_sensorless_data.step = 0U;
  s_6step_sensorless_data.direction = true;
  s_6step_sensorless_data.pwm_duty = 0.0f;
  s_6step_sensorless_data.zc_state = ZC_STATE_FALLING;
  s_6step_sensorless_data.zc_threshold = 0.1f;
  s_6step_sensorless_data.bemf_filter_alpha = 0.1f;
  s_6step_sensorless_data.bemf_filter_seeded = false;
  s_6step_sensorless_data.commutation_pending = false;
  s_6step_sensorless_data.estimated_speed = 0.0f;
  s_6step_sensorless_data.commutation_period = MAX_COMMUTATION_PERIOD_US;
  s_6step_sensorless_data.mode = MOTOR_MODE_IDLE;

  for (MotorPhase_t phase = MOTOR_PHASE_A; phase < NUM_MOTOR_PHASES; phase++) {
    s_6step_sensorless_data.bemf[phase] = 0.0f;
    s_6step_sensorless_data.bemf_filtered[phase] = 0.0f;
  }

  /* Initialize PID */
  pid_init(&motor->control.current, &motor->config->current_pid_config);
  pid_init(&motor->control.velocity, &motor->config->velocity_pid_config);

  /* Initialize hardware */
  if (!hal_pwm_init(&config->pwm_config) || !hal_adc_init(&config->adc_config) || !hal_gpio_init()) {
    s_6step_sensorless_data.mode = MOTOR_MODE_ERROR;
    return MOTOR_INIT_ERROR;
  }

  MotorError_t startup_res = _6step_sensorless_startup_sequence(motor);
  if (startup_res != MOTOR_OK) {
    return startup_res;
  }

  motor->state.last_update_time = hal_get_micros();
  motor->state.is_initialized = true;

  return MOTOR_OK;
}

static MotorError_t _6step_sensorless_deinit(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensorlessData_t *bldc_data = (struct BLDC6StepSensorlessData_t *)motor->private_data;

  _6step_bldc_stop_pwm_output();

  motor->state.is_initialized = false;
  bldc_data->mode = MOTOR_MODE_STOPPED;
  return MOTOR_OK;
}

static MotorError_t _6step_sensorless_update_state(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensorlessData_t *bldc_data = (struct BLDC6StepSensorlessData_t *)motor->private_data;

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

  MotorPhase_t floating_phase = _6step_bldc_determine_floating_phase(bldc_data->step);
  MotorPhase_t high_phase = MOTOR_PHASE_A;
  MotorPhase_t low_phase = MOTOR_PHASE_B;
  _6step_bldc_get_driven_phases(bldc_data->step, &high_phase, &low_phase);

  /*
   * The floating terminal sits on the star point plus its own BEMF, not on ground
   * With ea + eb + ec = 0 the star point is (V_high + V_low) / 2 + e_float / 2, so
   * V_float - (V_high + V_low) / 2 = 1.5 * e_float, which crosses zero exactly with the BEMF
   */
  float virtual_neutral = 0.5f * (motor->state.phase_voltages[high_phase] + motor->state.phase_voltages[low_phase]);
  bldc_data->bemf[floating_phase] = motor->state.phase_voltages[floating_phase] - virtual_neutral;

  /* Seed the filter on the first sample after commutation, the old value belongs to a different step */
  if (!bldc_data->bemf_filter_seeded) {
    bldc_data->bemf_filtered[floating_phase] = bldc_data->bemf[floating_phase];
    bldc_data->bemf_filter_seeded = true;
  } else {
    bldc_data->bemf_filtered[floating_phase] = (bldc_data->bemf_filter_alpha * bldc_data->bemf[floating_phase]) +
                                               ((1.0f - bldc_data->bemf_filter_alpha) * bldc_data->bemf_filtered[floating_phase]);
  }

  motor->state.velocity = bldc_data->estimated_speed;

  float conducting_current = _6step_bldc_get_conducting_current(motor, bldc_data->step);
  bldc_data->pwm_duty = _6step_bldc_run_control(motor, conducting_current, delta_time);

  return MOTOR_OK;
}

static MotorError_t _6step_sensorless_commutate(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensorlessData_t *bldc_data = (struct BLDC6StepSensorlessData_t *)motor->private_data;

  if (bldc_data->mode != MOTOR_MODE_RUNNING) {
    _6step_bldc_stop_pwm_output();
    return MOTOR_OK;
  }

  uint32_t now = hal_get_micros();

  /* Step 1, a scheduled commutation is due. Signed difference handles the timer rollover */
  if (bldc_data->commutation_pending) {
    if ((int32_t)(now - bldc_data->next_commutation_time) >= 0) {
      _6step_sensorless_apply_step(bldc_data, _6step_sensorless_next_step(bldc_data->step, bldc_data->direction), now);
    }
    return MOTOR_OK;
  }

  uint32_t since_commutation = now - bldc_data->last_commutation_time;

  /* Step 2, no zero crossing for too long means the rotor stalled or we lost sync */
  if (since_commutation > MAX_COMMUTATION_PERIOD_US) {
    bldc_data->mode = MOTOR_MODE_ERROR;
    bldc_data->estimated_speed = 0.0f;
    _6step_bldc_stop_pwm_output();
    return MOTOR_STALL_ERROR;
  }

  /* Step 3, blank right after commutation, the freewheeling diode clamps the floating phase until its current dies */
  uint32_t blanking_time = bldc_data->commutation_period / BLANKING_DIVISOR;
  if (since_commutation < blanking_time || since_commutation < MIN_COMMUTATION_PERIOD_US) {
    return MOTOR_OK;
  }

  /* Step 4, on zero crossing measure the period and schedule the commutation 30 electrical degrees (half a step) later */
  float bemf_value = bldc_data->bemf_filtered[_6step_bldc_determine_floating_phase(bldc_data->step)];
  if (_6step_sensorless_has_zero_crossed(bemf_value, bldc_data->zc_threshold, bldc_data->zc_state)) {
    bldc_data->commutation_period = now - bldc_data->last_zc_time;
    bldc_data->last_zc_time = now;

    float speed = _6step_bldc_period_to_velocity(bldc_data->commutation_period, motor->config->pole_pairs);
    bldc_data->estimated_speed = bldc_data->direction ? speed : -speed;

    bldc_data->next_commutation_time = now + (bldc_data->commutation_period / 2U);
    bldc_data->commutation_pending = true;
  }

  return MOTOR_OK;
}

static MotorError_t _6step_sensorless_update_pwm(struct Motor_t *motor) {
  if (motor == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BLDC6StepSensorlessData_t *bldc_data = (struct BLDC6StepSensorlessData_t *)motor->private_data;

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

void bldc_6step_sensorless_create_driver(struct Motor_t *motor) {
  if (motor != NULL) {
    motor->driver.init = _6step_sensorless_init;
    motor->driver.deinit = _6step_sensorless_deinit;
    motor->driver.update_state = _6step_sensorless_update_state;
    motor->driver.commutate = _6step_sensorless_commutate;
    motor->driver.update_pwm = _6step_sensorless_update_pwm;
    motor->driver.set_voltage = _6step_bldc_set_voltage;
    motor->driver.set_current = _6step_bldc_set_current;
    motor->driver.set_velocity = _6step_bldc_set_velocity;
    motor->driver.set_position = _6step_bldc_set_position;
    motor->driver.set_torque = _6step_bldc_set_torque;
  }
}