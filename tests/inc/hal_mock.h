#pragma once

/*******************************************************************************************************************************
 * @file   hal_mock.h
 *
 * @brief  Header file for the HAL mock for unit testing
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Inter-component Headers */
#include "hal.h"

/* Intra-component Headers */

/**
 * @defgroup TestHeaders Test files
 * @brief    Test headers for 3-phase inverters
 * @{
 */

/**
 * @brief Output state of one phase as last commanded through the HAL
 */
typedef enum {
  HAL_MOCK_PHASE_FLOAT = 0U, /**< Both switches off */
  HAL_MOCK_PHASE_LOW = 1U,   /**< Low side on */
  HAL_MOCK_PHASE_PWM = 2U,   /**< Switching with the stored duty */
  HAL_MOCK_PHASE_HIGH = 3U,  /**< High side fully on */
} HalMockPhaseState_t;

/**
 * @brief   Restore every mock value to its default, called before each test
 * @details Time starts at 1000us, bus at 24V, halls at 011, all HAL init calls succeed
 */
void hal_mock_reset(void);

/**
 * @brief   Set the value hal_get_micros() returns
 * @param   micros Timestamp (us)
 */
void hal_mock_set_test_micros(uint32_t micros);

/**
 * @brief   Make every hal_*_init() call return the given result
 * @param   success False to simulate a hardware init failure
 */
void hal_mock_set_init_result(bool success);

/**
 * @brief   Get the last duty written to each phase
 * @return  Array of NUM_MOTOR_PHASES duties (0.0 to 1.0)
 */
float *hal_mock_get_test_pwm_duty_cycles(void);

/**
 * @brief   Get the last output state of each phase
 * @return  Array of NUM_MOTOR_PHASES HalMockPhaseState_t values
 */
uint8_t *hal_mock_get_test_gpio_states(void);

/**
 * @brief   Get the phase voltages the mock ADC returns
 * @return  Array of NUM_MOTOR_PHASES voltages (V)
 */
float *hal_mock_get_test_phase_voltages(void);

/**
 * @brief   Get the phase currents the mock ADC returns
 * @return  Array of NUM_MOTOR_PHASES currents (A)
 */
float *hal_mock_get_test_phase_currents(void);

/**
 * @brief   Set one phase terminal voltage for the next ADC read
 * @param   phase Motor phase
 * @param   voltage Terminal voltage to ground (V)
 */
void hal_mock_set_test_phase_voltage(MotorPhase_t phase, float voltage);

/**
 * @brief   Set one phase current for the next ADC read
 * @param   phase Motor phase
 * @param   current Phase current, positive into the motor (A)
 */
void hal_mock_set_test_phase_current(MotorPhase_t phase, float current);

/**
 * @brief   Set the hall code hal_gpio_get_hall_state() returns
 * @param   hall_state Code read as A (MSB), B, C (LSB)
 */
void hal_mock_set_test_hall_state(uint8_t hall_state);

/**
 * @brief   Set the DC bus voltage the mock ADC returns
 * @param   voltage Bus voltage (V)
 */
void hal_mock_set_test_dc_voltage(float voltage);

/**
 * @brief   Set the encoder reading
 * @param   position Mechanical angle (rad)
 * @param   velocity Mechanical speed (rad/s)
 */
void hal_mock_set_test_encoder(float position, float velocity);

/** @} */
