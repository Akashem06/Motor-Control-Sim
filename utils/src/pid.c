/*******************************************************************************************************************************
 * @file   pid.c
 *
 * @brief  Source file for PID control loop
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stddef.h>

/* Inter-component Headers */

/* Intra-component Headers */
#include "math_utils.h"
#include "pid.h"

void pid_init(struct PidController_t *pid, const struct PidConfig_t *config) {
  if (pid == NULL) {
    return;
  }

  pid->config = config;
  pid_reset(pid);

  /* A NULL config leaves the controller unusable, pid_update then returns 0 */
  pid->is_initialized = (config != NULL);
}

void pid_reset(struct PidController_t *pid) {
  if (pid == NULL) {
    return;
  }

  pid->integral = 0.0f;
  pid->prev_error = 0.0f;
  pid->prev_measurement = 0.0f;
  pid->prev_derivative = 0.0f;
  pid->has_prev_sample = false;
}

float pid_update(struct PidController_t *pid, float set_point, float measurement, float delta_time) {
  if (pid == NULL || pid->is_initialized == false || pid->config == NULL) {
    return 0.0f;
  }

  const struct PidConfig_t *config = pid->config;
  float error = set_point - measurement;

  /* Derivative on measurement, d(error)/dt = -d(measurement)/dt while the setpoint is constant */
  float derivative = 0.0f;
  if (delta_time > 0.0f && pid->has_prev_sample) {
    float raw_derivative = -(measurement - pid->prev_measurement) / delta_time;
    derivative = (config->derivative_ema_alpha * raw_derivative) + ((1.0f - config->derivative_ema_alpha) * pid->prev_derivative);
    pid->prev_derivative = derivative;
  }

  /* Trapezoidal rule integral */
  float integral_step = config->ki * (0.5f * delta_time) * (error + pid->prev_error);

  float unclamped = (config->kp * error) + (pid->integral + integral_step) + (config->kd * derivative);
  float output = clamp(unclamped, config->output_min, config->output_max);

  /* Conditional integration, skip the step if it would push further into saturation */
  bool winding_up = (unclamped > config->output_max && integral_step > 0.0f) || (unclamped < config->output_min && integral_step < 0.0f);
  if (!winding_up) {
    pid->integral += integral_step;
  }

  pid->prev_error = error;
  pid->prev_measurement = measurement;
  pid->has_prev_sample = true;

  return output;
}
