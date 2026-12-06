/*******************************************************************************************************************************
 * @file   hal_mock.c
 *
 * @brief  Source file for the HAL mock for unit testing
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
#include "hal_mock.h"

/* Global variables used by our HAL stubs */
static float test_pwm_duty[NUM_MOTOR_PHASES] = { 0 };
static uint8_t test_gpio_state[NUM_MOTOR_PHASES] = { 0 }; /* HalMockPhaseState_t per phase */
static float test_phase_voltages[NUM_MOTOR_PHASES] = { 0 };
static float test_phase_currents[NUM_MOTOR_PHASES] = { 0 };
static uint32_t test_micros = 0;
static uint8_t test_hall_state = 0b011U;
static float test_dc_voltage = 24.0f;
static float test_encoder_position = 0.0f;
static float test_encoder_velocity = 0.0f;
static bool test_init_result = true;

bool hal_pwm_init(struct PwmConfig_t *config) {
  (void)config;
  return test_init_result;
}

bool hal_adc_init(struct AdcConfig_t *config) {
  (void)config;
  return test_init_result;
}

bool hal_gpio_init(void) {
  return test_init_result;
}

void hal_pwm_set_duty(MotorPhase_t phase, float duty) {
  if (phase < NUM_MOTOR_PHASES) {
    test_pwm_duty[phase] = duty;
    test_gpio_state[phase] = HAL_MOCK_PHASE_PWM;
  }
}

void hal_pwm_set_duties(float duty_a, float duty_b, float duty_c) {
  test_pwm_duty[MOTOR_PHASE_A] = duty_a;
  test_pwm_duty[MOTOR_PHASE_B] = duty_b;
  test_pwm_duty[MOTOR_PHASE_C] = duty_c;
  for (int i = 0; i < NUM_MOTOR_PHASES; i++) {
    test_gpio_state[i] = HAL_MOCK_PHASE_PWM;
  }
}

void hal_gpio_set_phase_high(MotorPhase_t phase) {
  if (phase < NUM_MOTOR_PHASES) {
    test_gpio_state[phase] = HAL_MOCK_PHASE_HIGH;
  }
}

void hal_gpio_set_phase_low(MotorPhase_t phase) {
  if (phase < NUM_MOTOR_PHASES) {
    test_gpio_state[phase] = HAL_MOCK_PHASE_LOW;
  }
}

void hal_gpio_set_phase_float(MotorPhase_t phase) {
  if (phase < NUM_MOTOR_PHASES) {
    test_gpio_state[phase] = HAL_MOCK_PHASE_FLOAT;
  }
}

void hal_adc_start_conversion(void) {
  /* In tests conversion is immediate */
}

void hal_adc_get_phase_voltages(float *voltages) {
  for (int i = 0; i < NUM_MOTOR_PHASES; i++) {
    voltages[i] = test_phase_voltages[i];
  }
}

void hal_adc_get_phase_currents(float *currents) {
  for (int i = 0; i < NUM_MOTOR_PHASES; i++) {
    currents[i] = test_phase_currents[i];
  }
}

/* Return a fixed temperature */
float hal_adc_get_temperature(void) {
  return 25.0f;
}

/* Return a fixed DC voltage */
float hal_adc_get_dc_voltage(void) {
  return test_dc_voltage;
}

/* Return a simulated microsecond timestamp */
uint32_t hal_get_micros(void) {
  return test_micros;
}

void hal_delay_us(uint32_t delay_us) {
  /* Delays advance mock time, so time based logic behaves like on target */
  test_micros += delay_us;
}

void hal_delay_ms(uint32_t delay_ms) {
  test_micros += delay_ms * 1000U;
}

bool hal_gpio_init_hall_sensors(void) {
  return test_init_result;
}

uint8_t hal_gpio_get_hall_state(void) {
  return test_hall_state;
}

bool hal_encoder_init(void) {
  return test_init_result;
}

float hal_encoder_get_position(void) {
  return test_encoder_position;
}

float hal_encoder_get_velocity(void) {
  return test_encoder_velocity;
}

/*******************************************************************************************************************************
 * HAL Mock Layer
 *******************************************************************************************************************************/

void hal_mock_reset(void) {
  memset(test_pwm_duty, 0, sizeof(test_pwm_duty));
  memset(test_gpio_state, 0, sizeof(test_gpio_state));
  memset(test_phase_voltages, 0, sizeof(test_phase_voltages));
  memset(test_phase_currents, 0, sizeof(test_phase_currents));
  test_micros = 1000; /* start time in microseconds */
  test_hall_state = 0b011U;
  test_dc_voltage = 24.0f;
  test_encoder_position = 0.0f;
  test_encoder_velocity = 0.0f;
  test_init_result = true;
}

void hal_mock_set_test_micros(uint32_t micros) {
  test_micros = micros;
}

void hal_mock_set_init_result(bool success) {
  test_init_result = success;
}

float *hal_mock_get_test_pwm_duty_cycles(void) {
  return test_pwm_duty;
}

uint8_t *hal_mock_get_test_gpio_states(void) {
  return test_gpio_state;
}

float *hal_mock_get_test_phase_voltages(void) {
  return test_phase_voltages;
}

float *hal_mock_get_test_phase_currents(void) {
  return test_phase_currents;
}

void hal_mock_set_test_phase_voltage(MotorPhase_t phase, float voltage) {
  test_phase_voltages[phase] = voltage;
}

void hal_mock_set_test_phase_current(MotorPhase_t phase, float current) {
  test_phase_currents[phase] = current;
}

void hal_mock_set_test_hall_state(uint8_t hall_state) {
  test_hall_state = hall_state;
}

void hal_mock_set_test_dc_voltage(float voltage) {
  test_dc_voltage = voltage;
}

void hal_mock_set_test_encoder(float position, float velocity) {
  test_encoder_position = position;
  test_encoder_velocity = velocity;
}
