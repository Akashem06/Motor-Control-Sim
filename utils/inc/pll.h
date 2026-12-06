#pragma once

/*******************************************************************************************************************************
 * @file   pll.h
 *
 * @brief  Header file for Phase Lock Loop
 *
 * @date   2025-08-03
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>

/* Inter-component Headers */

/* Intra-component Headers */
#include "utils_error.h"

/**
 * @defgroup PLLControl_Utils Phase Lock Loop Controller
 * @brief    Phase Lock Loop Control utilities for 3-phase inverters
 * @{
 */

/**
 * @brief   PLL configuration
 * @details Field order is mirrored by scripts/pll_visualizer/pll_interface.py, keep them in sync
 */
struct PLLConfig_t {
  float kp;              /**< Proportional gain (rad/s per rad of error) */
  float ki;              /**< Integral gain (rad/s^2 per rad of error) */
  float max_omega;       /**< Speed estimate limit, applied to the integrator and output (rad/s) */
  float filter_alpha;    /**< Weight of the previous speed output (0.0 is no filtering, close to 1.0 is heavy) */
  bool enable_filtering; /**< Low-pass filter the reported speed */
};

/**
 * @brief   PLL state
 * @details Field order is mirrored by scripts/pll_visualizer/pll_interface.py, keep them in sync
 */
struct PLLState_t {
  float integrator;              /**< Integral path, the steady state speed estimate (rad/s) */
  float prev_error;              /**< Previous phase error (rad) */
  float theta;                   /**< Angle estimate in [0, 2π) (rad) */
  float omega;                   /**< Reported speed estimate, filtered if enabled (rad/s) */
  float max_error;               /**< Largest phase error magnitude seen (rad) */
  bool is_converged;             /**< True while the phase error is under the convergence threshold */
  const struct PLLConfig_t *cfg; /**< Pointer to the PLL config */
};

/**
 * @brief   Initialize a PLL with zero angle and speed
 * @param   state Pointer to the PLL state
 * @param   cfg Pointer to the PLL config, must outlive the state
 * @return  UTILS_OK if successful
 *          UTILS_INVALID_ARGS if a pointer is null
 */
UtilsError_t pll_init(struct PLLState_t *state, const struct PLLConfig_t *cfg);

/**
 * @brief   Advance the PLL one step
 * @details PI on the phase error gives the speed, which is integrated into the angle.
 *          Positive phase_error means the true angle leads the estimate
 * @param   state Pointer to the PLL state
 * @param   phase_error True angle minus estimated angle, or its sine (rad)
 * @param   dt Time step (s), must be positive
 * @param   theta_out Angle estimate in [0, 2π) (rad)
 * @param   omega_out Speed estimate (rad/s)
 * @return  UTILS_OK if successful
 *          UTILS_INVALID_ARGS if a pointer is null or dt is not positive
 *          UTILS_UNINITIALIZED if the state has no config
 */
UtilsError_t pll_update(struct PLLState_t *state, float phase_error, float dt, float *theta_out, float *omega_out);

/** @} */
