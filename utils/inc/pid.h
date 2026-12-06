#pragma once

/*******************************************************************************************************************************
 * @file   pid.h
 *
 * @brief  Header file for PID control loop
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>

/* Inter-component Headers */

/* Intra-component Headers */

/**
 * @defgroup PIDControl_Utils PID Control loop
 * @brief    PID Control loop utilities for 3-phase inverters
 * @{
 */

/**
 * @brief   PID Controller configuration class
 */
struct PidConfig_t {
  float kp;                   /**< Proportional constant */
  float ki;                   /**< Integral constant */
  float kd;                   /**< Derivative constant */
  float output_min;           /**< Minimum output */
  float output_max;           /**< Maximum output */
  float derivative_ema_alpha; /**< IIR Filter alpha for low-pass filtering (1.0 disables filtering) */
};

/**
 * @brief   PID Controller storage class
 */
struct PidController_t {
  const struct PidConfig_t *config; /**< Pointer to the PID config class */
  float integral;                   /**< Integral term, already scaled by ki so gain changes do not bump the output */
  float prev_error;                 /**< Previous error for the trapezoidal integral */
  float prev_measurement;           /**< Previous measurement for the derivative */
  float prev_derivative;            /**< Previous derivative calculation for low-pass filter */
  bool has_prev_sample;             /**< True once one update has run, so the derivative is valid */
  bool is_initialized;              /**< Initialized flag */
};

/**
 * @brief   Initialize the PID Controller class
 * @param   pid Pointer to the PID Controller class
 * @param   config Pointer to the PID config class
 */
void pid_init(struct PidController_t *pid, const struct PidConfig_t *config);

/**
 * @brief   Clear the integral and derivative history, keeping the config
 * @details Call when switching control modes so stale integral does not cause a jump
 * @param   pid Pointer to the PID Controller class
 */
void pid_reset(struct PidController_t *pid);

/**
 * @brief   Update the PID Controller output
 * @details Derivative acts on the measurement, so setpoint steps do not kick the output.
 *          Anti-windup uses conditional integration, the integral only grows when it does not push further into saturation
 * @param   pid Pointer to the PID Controller class
 * @param   set_point Desired value
 * @param   measurement Latest measurement
 * @param   delta_time Time difference between last measurement and current measurement (s)
 * @return  Updated float output, clamped to [output_min, output_max]
 */
float pid_update(struct PidController_t *pid, float set_point, float measurement, float delta_time);

/** @} */
