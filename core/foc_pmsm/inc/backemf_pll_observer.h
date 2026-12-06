#pragma once

/*******************************************************************************************************************************
 * @file   backemf_pll_observer.h
 *
 * @brief  Header file for FOC back-EMF and PLL observer
 *
 * @date   2025-07-20
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdint.h>
#include <stdbool.h>

/* Inter-component Headers */

/* Intra-component Headers */
#include "foc_observer.h"
#include "motor_error.h"
#include "pll.h"

/**
 * @defgroup FOC_Observers FOC observers
 * @brief    FOC observers
 * @{
 */


/**
 * @brief Back-EMF PLL observer configuration parameters
 */
struct BackEMFPLLConfig_t {
    struct PLLConfig_t pll_cfg; /**< PLL Config */
    float Rs;                   /**< Stator resistance [Ohm] */
    float Ls;                   /**< Stator inductance [H] */
    float lambda_pm;            /**< Permanent magnet flux linkage [Wb] */
    float min_speed;            /**< Minimum speed for observer operation [rad/s] */
    float max_speed;            /**< Maximum speed limit [rad/s] */
};

/**
 * @brief Back-EMF PLL observer internal state
 */
struct BackEMFPLLData_t {
  struct PLLState_t pll_state;             /**< PLL tracking the BEMF angle */
  const struct BackEMFPLLConfig_t *config; /**< Configuration parameters */

  /* Back-EMF estimation */
  float bemf_alpha;     /**< Alpha-axis back-EMF [V] */
  float bemf_beta;      /**< Beta-axis back-EMF [V] */
  float bemf_magnitude; /**< Back-EMF magnitude [V] */
  float prev_i_alpha;   /**< Previous alpha-axis current for Ls*di/dt [A] */
  float prev_i_beta;    /**< Previous beta-axis current for Ls*di/dt [A] */
  bool has_prev_current; /**< True once a previous current sample exists */

  float position_radians; /**< Estimated rotor electrical angle [rad] */
  float angular_velocity; /**< Estimated rotor electrical speed [rad/s] */

  /* Status flags */
  bool is_initialized; /**< Initialization status */

  /* Statistics/debugging */
  uint32_t update_count; /**< Update cycle counter */
};

/**
 * @brief   Register the Back-EMF PLL observer driver functions into an observer
 * @details Call observer->driver.init afterwards to reset the estimate
 * @param   observer Pointer to FOC observer structure
 * @param   config Pointer to configuration parameters, must outlive the observer
 * @return  MOTOR_OK if successful
 *          MOTOR_INVALID_ARGS if a pointer is null
 */
MotorError_t foc_observer_backemf_pll_create_driver(struct FOCObserver_t *observer, const struct BackEMFPLLConfig_t *config);

/**
 * @brief   Get observer status and statistics
 * @param   observer Pointer to FOC observer structure
 * @param   is_converged Convergence status flag
 * @param   update_count Number of updates performed
 * @param   max_error Maximum phase error observed [rad]
 * @return  MOTOR_OK if successful
 *          MOTOR_INVALID_ARGS if a pointer is null
 *          MOTOR_UNINITIALIZED if the observer was not initialized
 */
MotorError_t foc_observer_backemf_pll_get_status(const struct FOCObserver_t *observer,
                                                 bool *is_converged,
                                                 uint32_t *update_count,
                                                 float *max_error);

/**
 * @brief   Get estimated back-EMF components
 * @param   observer Pointer to FOC observer structure
 * @param   bemf_alpha Alpha-axis back-EMF [V]
 * @param   bemf_beta Beta-axis back-EMF [V]
 * @param   bemf_mag Back-EMF magnitude [V]
 * @return  MOTOR_OK if successful
 *          MOTOR_INVALID_ARGS if a pointer is null
 *          MOTOR_UNINITIALIZED if the observer was not initialized
 */
MotorError_t foc_observer_backemf_pll_get_bemf(const struct FOCObserver_t *observer,
                                               float *bemf_alpha,
                                               float *bemf_beta, 
                                               float *bemf_mag);

/** @} */
