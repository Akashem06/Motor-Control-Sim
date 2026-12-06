#pragma once

/*******************************************************************************************************************************
 * @file   bldc_6step_common.h
 *
 * @brief  Header file for the common functions in sensored/sensorless BLDC driver
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>
#include <stdint.h>

/* Inter-component Headers */

/* Intra-component Headers */
#include "motor.h"

/**
 * @defgroup BLDCMotor BLDC motor class
 * @brief    Brushless DC motor class
 * @{
 */

/*******************************************************************************************************************************
 * Private defines and enums
 *******************************************************************************************************************************/

#define PHASE_A_HIGH_COMMUTATION_IDX 0U
#define PHASE_A_LOW_COMMUTATION_IDX 1U
#define PHASE_B_HIGH_COMMUTATION_IDX 2U
#define PHASE_B_LOW_COMMUTATION_IDX 3U
#define PHASE_C_HIGH_COMMUTATION_IDX 4U
#define PHASE_C_LOW_COMMUTATION_IDX 5U
#define NUM_COMMUTATION_STEPS 6U

#define DEFAULT_STARTUP_DUTY 0.20f             // Default startup PWM duty cycle (in decimal)
#define DEFAULT_ALIGNMENT_TIME_MS 500U         // Default time for initial rotor alignment (in ms)
#define STARTUP_MIN_PERIOD_US 50000U           // Slowest commutation period during startup (20Hz)
#define STARTUP_MAX_PERIOD_US 5000U            // Fastest commutation period during startup (200Hz)
#define DEFAULT_STARTUP_STEPS 12U              // Number of open-loop commutation steps during startup
#define STARTUP_ACCELERATION_FACTOR 0.8f       // Acceleration factor for each step (smaller = faster)
#define STARTUP_DUTY_INCREMENT_PER_STEP 0.05f  // PWM duty cycle increment per step during startup
#define MAX_STALL_TIME_MS 500U                 // Maximum time without movement before stall detection
#define SPEED_TIMEOUT_US 100000U               // No commutation for this long means the rotor is stopped

/*******************************************************************************************************************************
 * Variables
 *******************************************************************************************************************************/

extern const uint8_t bldc_6step_commutation_table[NUM_COMMUTATION_STEPS][NUM_COMMUTATION_STEPS];

/*******************************************************************************************************************************
 * Function definitions
 *******************************************************************************************************************************/

/**
 * @brief   Sets the PWM duty cycle or low/float state for each motor phase based on the commutation
 * map
 * @param   commutation The 6-element array representing the current commutation step (1U for
 * active, 0U for inactive)
 * @param   pwm_duty The PWM duty cycle to apply to the HIGH side of the active phase
 */
void _6step_bldc_set_phase_outputs(const uint8_t commutation[NUM_COMMUTATION_STEPS], float pwm_duty);

/**
 * @brief   Determines the floating (un-driven) phase for a given 6-step commutation step
 * @param   step The current commutation step (0-5)
 * @return  MotorPhase_t corresponding to the floating phase
 */
MotorPhase_t _6step_bldc_determine_floating_phase(uint8_t step);

/**
 * @brief   Determines the high side and low side driven phases for a commutation step
 * @param   step The current commutation step (0-5)
 * @param   high_phase Output phase PWMed on its high side
 * @param   low_phase Output phase held on its low side
 */
void _6step_bldc_get_driven_phases(uint8_t step, MotorPhase_t *high_phase, MotorPhase_t *low_phase);

/**
 * @brief   Determines the current through the two conducting phases
 * @details Current enters the high side phase and leaves the low side phase, so i_high = -i_low.
 *          Averaging (i_high - i_low) / 2 rejects common offset on the two sensors
 * @param   motor Pointer to the motor instance
 * @param   step The current commutation step (0-5)
 * @return  Conducting current, positive when driving forward torque (A)
 */
float _6step_bldc_get_conducting_current(const struct Motor_t *motor, uint8_t step);

/**
 * @brief   Convert a 60 electrical degree commutation period to mechanical velocity
 * @param   period_us Time for one commutation step (us)
 * @param   pole_pairs Number of motor pole pairs
 * @return  Mechanical velocity (rad/s), 0 if the period or pole pairs are 0
 */
float _6step_bldc_period_to_velocity(uint32_t period_us, uint8_t pole_pairs);

/**
 * @brief   Sets all phase currents to 0 and stops all PWM output
 */
void _6step_bldc_stop_pwm_output(void);

/**
 * @brief   Compute the PWM duty for the active control mode
 * @param   motor Pointer to the motor instance
 * @param   conducting_current Current through the driven phases (A)
 * @param   delta_time Control loop time step (s)
 * @return  Duty cycle clamped to 0.0 to 1.0
 */
float _6step_bldc_run_control(struct Motor_t *motor, float conducting_current, float delta_time);

/** @brief  Set a voltage setpoint, clamped to max_voltage, and switch to voltage mode */
MotorError_t _6step_bldc_set_voltage(struct Motor_t *motor, float voltage);

/** @brief  Set a current setpoint, clamped to max_current, and switch to current mode */
MotorError_t _6step_bldc_set_current(struct Motor_t *motor, float current);

/** @brief  Set a velocity setpoint (rad/s), clamped to max_velocity, and switch to velocity mode */
MotorError_t _6step_bldc_set_velocity(struct Motor_t *motor, float velocity);

/** @brief  Set a position setpoint (rad) and switch to position mode */
MotorError_t _6step_bldc_set_position(struct Motor_t *motor, float position);

/** @brief  Set a torque setpoint (Nm), converted to current with the torque constant */
MotorError_t _6step_bldc_set_torque(struct Motor_t *motor, float torque);

/** @} */
