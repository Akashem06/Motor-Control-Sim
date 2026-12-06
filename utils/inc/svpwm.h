#pragma once

/*******************************************************************************************************************************
 * @file   svpwm.h
 *
 * @brief  Header file for Space vector Pulse-width Modulation
 *
 * @date   2025-08-03
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>

/* Inter-component Headers */

/* Intra-component Headers */
#include "math_utils.h"
#include "utils_error.h"

/**
 * @defgroup SVPWM_Utils Space vector Pulse-width Modulation
 * @brief    Space vector Pulse-width Modulation math utilities for 3-phase inverters
 * @{
 */

/** @brief  Largest vref_mag in the linear region, the circle inscribed in the hexagon (sqrt(3) / 2) */
#define SVPWM_MAX_LINEAR_MAGNITUDE SQRT3_OVER_2

/**
 * @brief   Generate SVPWM duty cycles using angle-based sector detection
 * @details vref_mag is |Vref| / (2/3 * Vdc), the fraction of an active vector length.
 *          It is clamped to SVPWM_MAX_LINEAR_MAGNITUDE, which is a phase voltage peak of Vdc / sqrt(3)
 * @param   theta_e Angle of the voltage vector (radians, any value, normalized internally)
 * @param   vref_mag Normalized voltage magnitude (0.0 to SVPWM_MAX_LINEAR_MAGNITUDE)
 * @param   duty_A Pointer to store phase A duty cycle (0.0 to 1.0)
 * @param   duty_B Pointer to store phase B duty cycle (0.0 to 1.0)
 * @param   duty_C Pointer to store phase C duty cycle (0.0 to 1.0)
 * @return  UTILS_OK if successful
 *          UTILS_INVALID_ARGS if null pointers
 */
UtilsError_t svpwm_generate(float theta_e, float vref_mag, float *duty_A, float *duty_B, float *duty_C);

/**
 * @brief   Generate SVPWM duty cycles from a stationary frame voltage command
 * @details Vectors beyond the linear limit are scaled down, keeping their angle
 * @param   v_alpha α-axis voltage command (V)
 * @param   v_beta β-axis voltage command (V)
 * @param   v_bus DC bus voltage (V), must be positive
 * @param   duty_A Pointer to store phase A duty cycle (0.0 to 1.0)
 * @param   duty_B Pointer to store phase B duty cycle (0.0 to 1.0)
 * @param   duty_C Pointer to store phase C duty cycle (0.0 to 1.0)
 * @return  UTILS_OK if successful
 *          UTILS_INVALID_ARGS if null pointers or v_bus is not positive
 */
UtilsError_t svpwm_generate_alpha_beta(float v_alpha, float v_beta, float v_bus, float *duty_A, float *duty_B, float *duty_C);

/** @} */
