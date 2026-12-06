#pragma once

/*******************************************************************************************************************************
 * @file   motor.h
 *
 * @brief  Header file for the all motor control loops
 *
 * @date   2025-02-07
 * @author Aryan Kashem
 *******************************************************************************************************************************/

/* Standard library Headers */
#include <stdbool.h>
#include <stdint.h>

/* Inter-component Headers */
#include "hal.h"
#include "pid.h"

/* Intra-component Headers */
#include "motor_error.h"

/**
 * @defgroup MotorClass Motor storage class
 * @brief    Motor agonistic storage class
 * @{
 */

struct Motor_t;

/**
 * @brief   Control modes
 */
typedef enum {
  CONTROL_MODE_VOLTAGE,  /**< Voltage control */
  CONTROL_MODE_CURRENT,  /**< Current control */
  CONTROL_MODE_VELOCITY, /**< Velocity control */
  CONTROL_MODE_POSITION, /**< Position control */
  CONTROL_MODE_TORQUE    /**< Torque control */
} ControlMode_t;

/**
 * @brief   Motor types
 */
typedef enum {
  MOTOR_TYPE_BLDC,   /**< Brushless DC */
  MOTOR_TYPE_PMSM,   /**< Permanent Magnet Synchronous */
  MOTOR_TYPE_STEPPER /**< Stepper Motor */
} MotorType_t;

/**
 * @brief   Control methods
 */
typedef enum {
  CONTROL_METHOD_SIX_STEP,   /**< Basic 6-step commutation */
  CONTROL_METHOD_FOC,        /**< Field Oriented Control */
  CONTROL_METHOD_DTC,        /**< Direct Torque Control */
  CONTROL_METHOD_SENSORLESS, /**< Sensorless (Back-EMF based) */
  CONTROL_METHOD_VF          /**< V/f Control */
} ControlMethod_t;

/**
 * @brief   Motor operating mode, shared by all drivers
 */
typedef enum {
  MOTOR_MODE_IDLE,       /**< Motor is in idle state (Just initialized) */
  MOTOR_MODE_STOPPED,    /**< Motor is stopped */
  MOTOR_MODE_ALIGNING,   /**< Initial rotor alignment phase */
  MOTOR_MODE_OPEN_LOOP,  /**< Open-loop startup sequence */
  MOTOR_MODE_TRANSITION, /**< Transition from open to closed loop */
  MOTOR_MODE_RUNNING,    /**< Normal closed-loop operation */
  MOTOR_MODE_BRAKING,    /**< Active braking */
  MOTOR_MODE_ERROR       /**< Error state */
} MotorMode_t;

/**
 * @brief   Motor state storage class
 */
struct MotorState_t {
  float phase_voltages[NUM_MOTOR_PHASES]; /**< Phase terminal voltages to ground (V) */
  float phase_currents[NUM_MOTOR_PHASES]; /**< Phase currents, positive into the motor (A) */
  float dc_voltage;                       /**< DC bus voltage (V) */
  float position;                         /**< Mechanical position (rad) */
  float velocity;                         /**< Mechanical velocity (rad/s) */
  float temperature;                      /**< Motor temperature*/
  bool is_initialized;                    /**< Initialization state */
  uint32_t last_update_time;              /**< Timestamp of last state update */
};

/**
 * @brief   Motor configuration class
 */
struct MotorConfig_t {
  MotorType_t type;                       /**< Motor type selection */
  ControlMethod_t control_method;         /**< Motor control method selection */
  ControlMode_t control_mode;             /**< Initial control mode, copied into Motor_t on init */
  uint8_t pole_pairs;                     /**< Number of pole pairs */
  float phase_resistance;                 /**< Phase resistance (Ohm) */
  float phase_inductance;                 /**< Phase inductance (H) */
  float max_current;                      /**< Maximum phase current magnitude (A) */
  float max_voltage;                      /**< Maximum DC bus voltage (V) */
  float max_velocity;                     /**< Maximum mechanical velocity (rad/s) */
  float min_startup_speed;                /**< Minimum startup speed (rad/s) */
  float torque_constant;                  /**< Torque constant of the motor (Nm/A) */
  struct PidConfig_t current_pid_config;  /**< Current PID Configuration */
  struct PidConfig_t voltage_pid_config;  /**< Voltage PID Configuration */
  struct PidConfig_t velocity_pid_config; /**< Velocity PID Configuration */
  struct PidConfig_t position_pid_config; /**< Position PID Configuration, output is a velocity setpoint */

  struct PwmConfig_t pwm_config; /**< PWM peripheral configuration */
  struct AdcConfig_t adc_config; /**< ADC peripheral configuration */
};

struct MotorDriver_t {
  MotorError_t (*init)(struct Motor_t *motor, struct MotorConfig_t *config); /**< Motor initializer */
  MotorError_t (*deinit)(struct Motor_t *motor);                             /**< Motor deinitializer */

  MotorError_t (*update_state)(struct Motor_t *motor); /**< Update motor state */
  MotorError_t (*commutate)(struct Motor_t *motor);    /**< Commutate motor */
  MotorError_t (*update_pwm)(struct Motor_t *motor);   /**< Update motor PWM */

  MotorError_t (*set_voltage)(struct Motor_t *motor, float voltage);   /**< Update voltage setpoint */
  MotorError_t (*set_current)(struct Motor_t *motor, float current);   /**< Update current setpoint */
  MotorError_t (*set_velocity)(struct Motor_t *motor, float velocity); /**< Update velocity setpoint */
  MotorError_t (*set_position)(struct Motor_t *motor, float position); /**< Update position setpoint */
  MotorError_t (*set_torque)(struct Motor_t *motor, float torque);     /**< Update torque setpoint */

  MotorError_t (*foc_transform)(struct Motor_t *motor);     /**< Clarke/Park transforms */
  MotorError_t (*estimate_position)(struct Motor_t *motor); /**< For sensorless */
  MotorError_t (*estimate_speed)(struct Motor_t *motor);    /**< For sensorless */
};

/**
 * @brief   Motor storage class
 */
struct Motor_t {
  struct MotorConfig_t *config; /**< Pointer to the motor configuration class */
  struct MotorDriver_t driver;  /**< Motor driver */
  struct MotorState_t state;    /**< Motor state */
  MotorError_t motor_error;     /**< Motor error tracker */
  ControlMode_t control_mode;   /**< Active control mode, changed by the setpoint setters */

  /**
   * @brief   Control loop setpoints
   */
  struct {
    float voltage;  /**< Setpoint voltage */
    float current;  /**< Setpoint current */
    float velocity; /**< Setpoint velocity */
    float position; /**< Setpoint position */
    float torque;   /**< Setpoint torque */
  } setpoint;

  /**
   * @brief   Control loop PID controllers
   */
  struct {
    struct PidController_t current;  /**< Current PID controller */
    struct PidController_t velocity; /**< Velocity PID controller */
    struct PidController_t position; /**< Position PID controller */
  } control;

  void *private_data; /**< Private data for motor-specific data */
};

/**
 * @brief   Main control loop for the motor
 * @param   motor Pointer to the motor instance
 * @return  MOTOR_OK if the update, commutation and PWM steps all succeeded
 *          The first failing step's error otherwise
 */
MotorError_t motor_run(struct Motor_t *motor);

/**
 * @brief   Check the latest sampled state against the configured limits
 * @details Overcurrent uses the current magnitude, so it trips for both directions
 * @param   motor Pointer to the motor instance
 * @return  MOTOR_OK if within limits
 *          MOTOR_OVERVOLTAGE_ERROR if the DC bus exceeds max_voltage
 *          MOTOR_OVERCURRENT_ERROR if any phase current magnitude exceeds max_current
 */
MotorError_t motor_check_limits(const struct Motor_t *motor);

/**
 * @brief   Compute the control loop time step and update the timestamp
 * @details Drivers seed last_update_time at the end of init, so integrators never see a huge first step
 * @param   motor Pointer to the motor instance
 * @return  Time since the previous call (s)
 */
float motor_update_delta_time(struct Motor_t *motor);

/** @} */
