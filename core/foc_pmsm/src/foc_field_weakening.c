/*******************************************************************************************************************************
 * @file   foc_field_weakening.c
 *
 * @brief  Source file for FOC field weakening library
 *
 * @date   2025-06-21
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <math.h>
#include <stddef.h>

/* Inter-component Headers */
#include "math_utils.h"

/* Intra-component Headers */
#include "foc_field_weakening.h"

MotorError_t field_weakening_init(struct FieldWeakeningState_t *state, const struct FieldWeakeningConfig_t *config) {
  if (state == NULL || config == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  state->id_ref = 0.0f;
  state->config = config;

  return MOTOR_OK;
}

MotorError_t field_weakening_update(struct FieldWeakeningState_t *state, float vd, float vq, float vbus) {
  if (state == NULL || state->config == NULL) {
    return MOTOR_INVALID_ARGS;
  }

  float v_mag = sqrtf((vd * vd) + (vq * vq));

  /* SVPWM can only produce a voltage vector up to Vdc / sqrt(3) in the linear region */
  float v_max_allowed = state->config->voltage_margin * vbus * INV_SQRT3;

  /* Positive error means we are demanding more voltage than the inverter can give */
  float voltage_error = v_mag - v_max_allowed;

  /*
   * If we are demanding too much, make Id_ref more negative
   * This weakens the magnet flux and the BEMF it makes, giving more speed for less torque
   */
  state->id_ref -= state->config->k_fw * voltage_error;
  state->id_ref = clamp(state->id_ref, state->config->id_min, state->config->id_max);

  return MOTOR_OK;
}
