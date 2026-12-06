#pragma once

/*******************************************************************************************************************************
 * @file   test_helpers.h
 *
 * @brief  Header file for shared test fixtures and tolerances
 *
 * @date   2026-12-06
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdint.h>

/* Inter-component Headers */
#include "bldc_6step_sensored.h"
#include "bldc_6step_sensorless.h"
#include "foc_sensored.h"
#include "motor.h"

/* Intra-component Headers */

/**
 * @defgroup TestHeaders Test files
 * @brief    Test headers for 3-phase inverters
 * @{
 */

#define TEST_TOL_EXACT 1e-6f    /**< Values computed with no rounding beyond one float op */
#define TEST_TOL_TIGHT 1e-4f    /**< Values from a few float ops or libm calls */
#define TEST_TOL_LOOSE 1e-2f    /**< Values from a simulation or many accumulated steps */
#define TEST_BUS_VOLTAGE 24.0f  /**< Default mock DC bus (V) */
#define TEST_MAX_CURRENT 20.0f  /**< Default phase current limit (A) */
#define TEST_MAX_VOLTAGE 48.0f  /**< Default bus voltage limit (V) */
#define TEST_MAX_VELOCITY 1000.0f /**< Default speed limit (rad/s) */
#define TEST_TORQUE_CONSTANT 0.1f /**< Default torque constant (Nm/A) */

/**
 * @brief   Fill a config with sane limits and zeroed PID gains
 * @details One pole pair, limits from the TEST_ defines, voltage control mode. Tests add the gains they need
 * @param   config Config to overwrite
 */
void test_config_defaults(struct MotorConfig_t *config);

/**
 * @brief   Zero a motor and start a sensorless 6-step driver through its open loop startup
 * @param   motor Motor to overwrite
 * @param   config Prepared config
 * @return  Driver private data, the test fails if init does not reach RUNNING
 */
struct BLDC6StepSensorlessData_t *test_start_sensorless(struct Motor_t *motor, struct MotorConfig_t *config);

/**
 * @brief   Zero a motor and start a sensored 6-step driver at the given hall code
 * @param   motor Motor to overwrite
 * @param   config Prepared config
 * @param   hall_state Hall code read during startup
 * @return  Driver private data, the test fails if init does not reach RUNNING
 */
struct BLDC6StepSensoredData_t *test_start_sensored(struct Motor_t *motor, struct MotorConfig_t *config, uint8_t hall_state);

/**
 * @brief   Zero a motor and start a sensored FOC driver
 * @param   motor Motor to overwrite
 * @param   config Prepared config
 * @return  Driver private data, the test fails if init does not reach RUNNING
 */
struct FOCSensoredData_t *test_start_foc(struct Motor_t *motor, struct MotorConfig_t *config);

/**
 * @brief   Build a proportional only PID config with an output range
 * @param   kp Proportional gain
 * @param   out_min Output lower limit
 * @param   out_max Output upper limit
 * @return  PID config with ki and kd at 0 and no derivative filtering
 */
struct PidConfig_t test_pid_p_only(float kp, float out_min, float out_max);

/**
 * @brief   Set the mock phase currents for a rotating current vector
 * @details ia, ib, ic follow the amplitude invariant inverse Clarke of id and iq at the electrical angle
 * @param   id d-axis current (A)
 * @param   iq q-axis current (A)
 * @param   theta_e Electrical angle (rad)
 */
void test_set_dq_currents(float id, float iq, float theta_e);

/** @} */
