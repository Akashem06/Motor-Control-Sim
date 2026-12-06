/*******************************************************************************************************************************
 * @file   pll.c
 *
 * @brief  Source file for Phase Lock Loop
 *
 * @date   2025-08-03
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

/* Inter-component Headers */

/* Intra-component Headers */
#include "math_utils.h"
#include "pll.h"

#define CONVERGENCE_THRESHOLD 0.05f /**< Phase error under which the PLL counts as locked (rad) */
#define MAX_PHASE_ERROR MATH_PI     /**< Phase error clamp, anything larger is ambiguous (rad) */

UtilsError_t pll_init(struct PLLState_t *state, const struct PLLConfig_t *cfg) {
  if (state == NULL || cfg == NULL) {
    return UTILS_INVALID_ARGS;
  }

  state->theta = 0.0f;
  state->omega = 0.0f;
  state->integrator = 0.0f;
  state->max_error = 0.0f;
  state->is_converged = false;
  state->prev_error = 0.0f;
  state->cfg = cfg;

  return UTILS_OK;
}

UtilsError_t pll_update(struct PLLState_t *state, float phase_error, float dt, float *theta_out, float *omega_out) {
  if (state == NULL || theta_out == NULL || omega_out == NULL || !(dt > 0.0f)) {
    return UTILS_INVALID_ARGS;
  }

  if (state->cfg == NULL) {
    return UTILS_UNINITIALIZED;
  }

  const struct PLLConfig_t *cfg = state->cfg;

  phase_error = clamp(phase_error, -MAX_PHASE_ERROR, MAX_PHASE_ERROR);

  float abs_error = fabsf(phase_error);
  if (abs_error > state->max_error) {
    state->max_error = abs_error;
  }
  state->is_converged = abs_error < CONVERGENCE_THRESHOLD;

  /* PI controller, the integrator holds the steady state speed so it shares the speed limit */
  state->integrator = clamp(state->integrator + (cfg->ki * phase_error * dt), -cfg->max_omega, cfg->max_omega);
  float omega = clamp((cfg->kp * phase_error) + state->integrator, -cfg->max_omega, cfg->max_omega);

  /* Integrate the unfiltered speed, filtering inside the loop would add lag and hurt stability */
  state->theta = normalize_angle(state->theta + (omega * dt));

  if (cfg->enable_filtering) {
    state->omega = (cfg->filter_alpha * state->omega) + ((1.0f - cfg->filter_alpha) * omega);
  } else {
    state->omega = omega;
  }

  state->prev_error = phase_error;

  *theta_out = state->theta;
  *omega_out = state->omega;

  return UTILS_OK;
}
