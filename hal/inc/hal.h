#pragma once

/*******************************************************************************************************************************
 * @file   hal.h
 *
 * @brief  Header file for the Hardware Abstraction Layer
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>
#include <stdint.h>

/* Inter-component Headers */

/* Intra-component Headers */

/**
 * @defgroup HAL Hardware abstraction layer
 * @brief    Hardware abstraction layer for the motor controller
 * @{
 */

/**
 * @brief   Motor phases
 */
typedef enum {
  MOTOR_PHASE_A, /**< Motor phase A */
  MOTOR_PHASE_B, /**< Motor phase B */
  MOTOR_PHASE_C, /**< Motor phase C */
  NUM_MOTOR_PHASES
} MotorPhase_t;

/**
 * @brief   PWM configuration structure
 */
struct PwmConfig_t {
  uint32_t frequency;        /**< PWM frequency in Hz */
  uint32_t dead_time_ns;     /**< Dead time in nanoseconds */
  uint16_t resolution;       /**< PWM resolution in bits */
  bool complementary_output; /**< Enable complementary output mode */
};

/**
 * @brief   ADC configuration structure
 */
struct AdcConfig_t {
  uint32_t sampling_freq; /**< ADC sampling frequency in Hz */
  uint16_t resolution;    /**< ADC resolution in bits */
  float v_ref;            /**< ADC reference voltage */
  float current_gain;     /**< Current sensor gain (V/A) */
  float voltage_gain;     /**< Voltage sensor gain (V/V) */
};

/**
 * @brief   Initialize the PWM interface
 * @param   config Pointer to the PWM config
 * @return  TRUE if initialization succeeds
 *          FALSE if initialization fails
 */
bool hal_pwm_init(struct PwmConfig_t *config);

/**
 * @brief   Initialize the ADC interface
 * @param   config Pointer to the ADC config
 * @return  TRUE if initialization succeeds
 *          FALSE if initialization fails
 */
bool hal_adc_init(struct AdcConfig_t *config);

/**
 * @brief   Initialize the GPIO interface
 * @return  TRUE if initialization succeeds
 *          FALSE if initialization fails
 */
bool hal_gpio_init(void);

/**
 * @brief   Drive a phase with its high side switch fully on
 * @param   phase Motor phase
 */
void hal_gpio_set_phase_high(MotorPhase_t phase);

/**
 * @brief   Drive a phase with its low side switch fully on
 * @param   phase Motor phase
 */
void hal_gpio_set_phase_low(MotorPhase_t phase);

/**
 * @brief   Turn off both switches of a phase so it floats
 * @param   phase Motor phase
 */
void hal_gpio_set_phase_float(MotorPhase_t phase);

/**
 * @brief   PWM one phase with a normalized high side duty cycle
 * @details Used by 6-step. A duty above 0 also takes the phase out of the float/low state
 * @param   phase Motor phase
 * @param   duty High side on-time ratio (0.0 to 1.0)
 */
void hal_pwm_set_duty(MotorPhase_t phase, float duty);

/**
 * @brief   PWM all three phases complementary with normalized duty cycles
 * @details Used by FOC. The backend converts each ratio to a compare value for its timer period
 * @param   duty_a Phase A high side on-time ratio (0.0 to 1.0)
 * @param   duty_b Phase B high side on-time ratio (0.0 to 1.0)
 * @param   duty_c Phase C high side on-time ratio (0.0 to 1.0)
 */
void hal_pwm_set_duties(float duty_a, float duty_b, float duty_c);

/**
 * @brief   Get a free running microsecond timestamp
 * @return  Time since HAL init (us), wraps at 2^32
 */
uint32_t hal_get_micros(void);

/**
 * @brief   Busy wait for a number of microseconds
 * @param   delay_us Delay (us)
 */
void hal_delay_us(uint32_t delay_us);

/**
 * @brief   Busy wait for a number of milliseconds
 * @param   delay_ms Delay (ms)
 */
void hal_delay_ms(uint32_t delay_ms);

/**
 * @brief   Start an ADC conversion and block until it completes
 */
void hal_adc_start_conversion(void);

/**
 * @brief   Read the phase terminal voltages from the last conversion
 * @param   voltages Output array of NUM_MOTOR_PHASES voltages to ground (V)
 */
void hal_adc_get_phase_voltages(float *voltages);

/**
 * @brief   Read the phase currents from the last conversion
 * @param   currents Output array of NUM_MOTOR_PHASES currents, positive into the motor (A)
 */
void hal_adc_get_phase_currents(float *currents);

/**
 * @brief   Read the DC bus voltage from the last conversion
 * @return  DC bus voltage (V)
 */
float hal_adc_get_dc_voltage(void);

/**
 * @brief   Read the motor temperature from the last conversion
 * @return  Temperature (C)
 */
float hal_adc_get_temperature(void);

/**
 * @brief   Initialize the hall sensor inputs
 * @return  TRUE if initialization succeeds
 *          FALSE if initialization fails
 */
bool hal_gpio_init_hall_sensors(void);

/**
 * @brief   Read the hall sensor state
 * @return  Hall bits as 0b(A)(B)(C), valid states are 1 to 6
 */
uint8_t hal_gpio_get_hall_state(void);

/**
 * @brief   Initialize the position encoder
 * @return  TRUE if initialization succeeds
 *          FALSE if initialization fails
 */
bool hal_encoder_init(void);

/**
 * @brief   Read the rotor mechanical position
 * @return  Mechanical angle (rad), 0 at the d-axis aligned to phase A
 */
float hal_encoder_get_position(void);

/**
 * @brief   Read the rotor mechanical velocity
 * @return  Mechanical velocity (rad/s)
 */
float hal_encoder_get_velocity(void);

/** @} */
