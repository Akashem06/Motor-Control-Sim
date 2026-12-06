#pragma once

/*******************************************************************************************************************************
 * @file   motor_error.h
 *
 * @brief  Header file for the Motor errors
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */

/* Inter-component Headers */

/* Intra-component Headers */

/**
 * @defgroup MotorClass Motor storage class
 * @brief    Motor agonistic storage class
 * @{
 */

/**
 * @brief   Motor error class
 */
typedef enum {
  MOTOR_OK,                /**< Success */
  MOTOR_INVALID_ARGS,      /**< Null pointer or out of range argument */
  MOTOR_UNINITIALIZED,     /**< Used before init */
  MOTOR_INIT_ERROR,        /**< Hardware or startup failed */
  MOTOR_OVERVOLTAGE_ERROR, /**< DC bus above max_voltage */
  MOTOR_OVERCURRENT_ERROR, /**< Phase current magnitude above max_current */
  MOTOR_HAL_ERROR,         /**< Invalid reading from the hardware, e.g. hall state 000 or 111 */
  MOTOR_INTERNAL_ERROR,    /**< Unexpected internal failure */
  MOTOR_STALL_ERROR,       /**< Rotor stopped or sensorless lost synchronization */
} MotorError_t;

/** @} */
