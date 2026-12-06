/*******************************************************************************************************************************
 * @file   backemf_pll_observer.c
 *
 * @brief  Source file for FOC back-EMF and PLL observer
 *
 * @date   2025-07-20
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
#include <stddef.h>

/* Inter-component Headers */
#include "math_utils.h"

/* Intra-component Headers */
#include "backemf_pll_observer.h"
#include "foc_observer.h"

#define MIN_BEMF_MAGNITUDE (0.01f) /**< Below this BEMF the angle is noise, so the PLL coasts [V] */

/* Static instance for private data */
static struct BackEMFPLLData_t s_backemf_pll_data = { 0 };

static void calculate_back_emf(struct BackEMFPLLData_t *bemf_pll_data, float v_alpha, float v_beta, float i_alpha, float i_beta, float dt) {
  const struct BackEMFPLLConfig_t *cfg = bemf_pll_data->config;

  /* Stator model e = v - Rs*i - Ls*di/dt, the inductive term needs one previous sample */
  float di_alpha_dt = 0.0f;
  float di_beta_dt = 0.0f;
  if (bemf_pll_data->has_prev_current) {
    di_alpha_dt = (i_alpha - bemf_pll_data->prev_i_alpha) / dt;
    di_beta_dt = (i_beta - bemf_pll_data->prev_i_beta) / dt;
  }

  bemf_pll_data->bemf_alpha = v_alpha - (cfg->Rs * i_alpha) - (cfg->Ls * di_alpha_dt);
  bemf_pll_data->bemf_beta = v_beta - (cfg->Rs * i_beta) - (cfg->Ls * di_beta_dt);
  bemf_pll_data->bemf_magnitude = sqrtf((bemf_pll_data->bemf_alpha * bemf_pll_data->bemf_alpha) + (bemf_pll_data->bemf_beta * bemf_pll_data->bemf_beta));

  bemf_pll_data->prev_i_alpha = i_alpha;
  bemf_pll_data->prev_i_beta = i_beta;
  bemf_pll_data->has_prev_current = true;
}

static void run_pll(struct BackEMFPLLData_t *bemf_pll_data, float dt) {
  /* Skip PLL if back-EMF magnitude is too small. We can assume it didn't move much */
  if (bemf_pll_data->bemf_magnitude < MIN_BEMF_MAGNITUDE) {
    return;
  }

  float sin_theta, cos_theta;
  fast_sin_cos(bemf_pll_data->pll_state.theta, &sin_theta, &cos_theta);

  /*
   * For rotor angle θ the BEMF is e = ω*λ*[-sin(θ), cos(θ)], leading the magnet flux by 90 degrees
   * -eα*cos(θ̂) - eβ*sin(θ̂) = ω*λ*sin(θ - θ̂), so dividing by |e| gives sin(θ - θ̂) scaled by the sign of ω
   * Multiplying by the speed sign keeps the loop gain positive when spinning backwards
   */
  float phase_error = (-(bemf_pll_data->bemf_alpha * cos_theta) - (bemf_pll_data->bemf_beta * sin_theta)) / bemf_pll_data->bemf_magnitude;
  if (bemf_pll_data->pll_state.integrator < 0.0f) {
    phase_error = -phase_error;
  }

  pll_update(&bemf_pll_data->pll_state, phase_error, dt, &bemf_pll_data->position_radians, &bemf_pll_data->angular_velocity);
}

static MotorError_t foc_observer_backemf_pll_init(struct FOCObserver_t *observer) {
  if (observer == NULL || observer->private_data == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  struct BackEMFPLLData_t *bemf_pll_data = (struct BackEMFPLLData_t *)observer->private_data;

  bemf_pll_data->bemf_alpha = 0.0f;
  bemf_pll_data->bemf_beta = 0.0f;
  bemf_pll_data->bemf_magnitude = 0.0f;
  bemf_pll_data->prev_i_alpha = 0.0f;
  bemf_pll_data->prev_i_beta = 0.0f;
  bemf_pll_data->has_prev_current = false;
  bemf_pll_data->update_count = 0U;
  bemf_pll_data->position_radians = 0.0f;
  bemf_pll_data->angular_velocity = 0.0f;

  if (pll_init(&bemf_pll_data->pll_state, &bemf_pll_data->config->pll_cfg) != UTILS_OK) {
    return MOTOR_INIT_ERROR;
  }

  observer->estimated_theta = 0.0f;
  observer->estimated_omega = 0.0f;
  bemf_pll_data->is_initialized = true;
  return MOTOR_OK;
}

static MotorError_t foc_observer_backemf_pll_update(struct FOCObserver_t *observer, float v_alpha, float v_beta, float i_alpha, float i_beta, float dt, float *theta_out,
                                                    float *omega_out) {
  if (observer == NULL || observer->private_data == NULL || theta_out == NULL || omega_out == NULL || !(dt > 0.0f)) {
    return MOTOR_INVALID_ARGS;
  }

  struct BackEMFPLLData_t *bemf_pll_data = (struct BackEMFPLLData_t *)observer->private_data;

  if (!bemf_pll_data->is_initialized) {
    return MOTOR_UNINITIALIZED;
  }

  calculate_back_emf(bemf_pll_data, v_alpha, v_beta, i_alpha, i_beta, dt);
  run_pll(bemf_pll_data, dt);

  observer->prev_theta = observer->estimated_theta;
  observer->prev_omega = observer->estimated_omega;
  observer->estimated_theta = bemf_pll_data->pll_state.theta;
  observer->estimated_omega = bemf_pll_data->pll_state.omega;

  *theta_out = observer->estimated_theta;
  *omega_out = observer->estimated_omega;

  bemf_pll_data->update_count++;
  return MOTOR_OK;
}

static MotorError_t foc_observer_backemf_pll_reset(struct FOCObserver_t *observer) {
  if (observer == NULL || observer->private_data == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  /* Reset dynamic state variables but keep configuration */
  return foc_observer_backemf_pll_init(observer);
}

MotorError_t foc_observer_backemf_pll_create_driver(struct FOCObserver_t *observer, const struct BackEMFPLLConfig_t *config) {
  if (observer == NULL || config == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  observer->driver.init = foc_observer_backemf_pll_init;
  observer->driver.update = foc_observer_backemf_pll_update;
  observer->driver.reset = foc_observer_backemf_pll_reset;
  observer->type = OBSERVER_TYPE_BACKEMF_PLL;
  observer->private_data = &s_backemf_pll_data;

  s_backemf_pll_data.config = config;
  s_backemf_pll_data.is_initialized = false;

  return MOTOR_OK;
}

MotorError_t foc_observer_backemf_pll_get_status(const struct FOCObserver_t *observer, bool *is_converged, uint32_t *update_count, float *max_error) {
  if (observer == NULL || observer->private_data == NULL || is_converged == NULL || update_count == NULL || max_error == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  const struct BackEMFPLLData_t *bemf_pll_data = (const struct BackEMFPLLData_t *)observer->private_data;
  if (!bemf_pll_data->is_initialized) {
    return MOTOR_UNINITIALIZED;
  }

  *is_converged = bemf_pll_data->pll_state.is_converged;
  *update_count = bemf_pll_data->update_count;
  *max_error = bemf_pll_data->pll_state.max_error;
  return MOTOR_OK;
}

MotorError_t foc_observer_backemf_pll_get_bemf(const struct FOCObserver_t *observer, float *bemf_alpha, float *bemf_beta, float *bemf_mag) {
  if (observer == NULL || observer->private_data == NULL || bemf_alpha == NULL || bemf_beta == NULL || bemf_mag == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  const struct BackEMFPLLData_t *bemf_pll_data = (const struct BackEMFPLLData_t *)observer->private_data;
  if (!bemf_pll_data->is_initialized) {
    return MOTOR_UNINITIALIZED;
  }

  *bemf_alpha = bemf_pll_data->bemf_alpha;
  *bemf_beta = bemf_pll_data->bemf_beta;
  *bemf_mag = bemf_pll_data->bemf_magnitude;
  return MOTOR_OK;
}
