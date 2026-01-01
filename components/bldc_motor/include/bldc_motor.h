/*
 * BLDC Motor Driver with FOC Control
 * Uses MCPWM for 3-phase PWM generation
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/mcpwm_prelude.h"
#include "as5600.h"
#include "foc.h"
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLDC_MCPWM_TIMER_RESOLUTION_HZ  10000000  // 10MHz, 1 tick = 0.1us
#define BLDC_MCPWM_PERIOD               500       // 50us = 20KHz PWM frequency

/**
 * @brief Motor control mode enumeration
 */
typedef enum {
    MOTOR_MODE_DISABLED = 0,    // Motor disabled (no PWM output)
    MOTOR_MODE_VOLTAGE,         // Open-loop voltage control
    MOTOR_MODE_VELOCITY,        // Closed-loop velocity control
    MOTOR_MODE_ANGLE,           // Closed-loop angle/position control
} motor_mode_t;

/**
 * @brief Motor direction enumeration
 */
typedef enum {
    MOTOR_DIR_CW = 1,           // Clockwise
    MOTOR_DIR_CCW = -1,         // Counter-clockwise
} motor_direction_t;

/**
 * @brief Motor pin configuration
 */
typedef struct {
    int pwm_u_gpio;             // Phase U PWM GPIO
    int pwm_v_gpio;             // Phase V PWM GPIO
    int pwm_w_gpio;             // Phase W PWM GPIO
    int enable_gpio;            // Driver enable GPIO (-1 if not used)
} bldc_motor_pins_t;

/**
 * @brief Motor configuration structure
 */
typedef struct {
    bldc_motor_pins_t pins;
    int mcpwm_group_id;         // MCPWM group (0 or 1)
    int pole_pairs;             // Number of motor pole pairs

    float voltage_supply;       // Power supply voltage (V)
    float voltage_limit;        // Maximum voltage limit (V)
    float velocity_limit;       // Maximum velocity (rad/s)

    // PID parameters for position control
    float pos_P;
    float pos_I;
    float pos_D;

    // PID parameters for velocity control
    float vel_P;
    float vel_I;
    float vel_D;
    float vel_lpf_Tf;           // Low-pass filter time constant

    float vel_output_ramp;      // Velocity PID output ramp rate
} bldc_motor_config_t;

/**
 * @brief Motor handle structure
 */
typedef struct {
    // MCPWM handles
    mcpwm_timer_handle_t timer;
    mcpwm_oper_handle_t operators[3];
    mcpwm_cmpr_handle_t comparators[3];
    mcpwm_gen_handle_t generators[3];

    // Encoder
    as5600_handle_t *encoder;

    // Configuration
    bldc_motor_config_t config;

    // Control state
    motor_mode_t mode;
    motor_direction_t sensor_direction;
    float zero_electric_angle;

    // Control targets
    float target_angle;
    float target_velocity;
    float target_voltage;

    // PID controllers
    pid_controller_t pid_angle;
    pid_controller_t pid_velocity;

    // Current state
    float shaft_angle;
    float shaft_velocity;
    float prev_shaft_angle;
    int64_t prev_time_us;

    bool initialized;
    bool enabled;
} bldc_motor_t;

/**
 * @brief Initialize BLDC motor
 *
 * @param motor Motor handle
 * @param config Motor configuration
 * @param encoder AS5600 encoder handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t bldc_motor_init(bldc_motor_t *motor, const bldc_motor_config_t *config,
                          as5600_handle_t *encoder);

/**
 * @brief Deinitialize BLDC motor
 *
 * @param motor Motor handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t bldc_motor_deinit(bldc_motor_t *motor);

/**
 * @brief Initialize FOC (calibrate sensor direction and zero angle)
 *
 * @param motor Motor handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t bldc_motor_init_foc(bldc_motor_t *motor);

/**
 * @brief Enable motor output
 *
 * @param motor Motor handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t bldc_motor_enable(bldc_motor_t *motor);

/**
 * @brief Disable motor output
 *
 * @param motor Motor handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t bldc_motor_disable(bldc_motor_t *motor);

/**
 * @brief Set motor control mode
 *
 * @param motor Motor handle
 * @param mode Control mode
 */
void bldc_motor_set_mode(bldc_motor_t *motor, motor_mode_t mode);

/**
 * @brief Set target angle (for angle control mode)
 *
 * @param motor Motor handle
 * @param angle Target angle in radians
 */
void bldc_motor_set_target_angle(bldc_motor_t *motor, float angle);

/**
 * @brief Set target velocity (for velocity control mode)
 *
 * @param motor Motor handle
 * @param velocity Target velocity in rad/s
 */
void bldc_motor_set_target_velocity(bldc_motor_t *motor, float velocity);

/**
 * @brief Set target voltage (for voltage control mode)
 *
 * @param motor Motor handle
 * @param voltage Target voltage in V
 */
void bldc_motor_set_target_voltage(bldc_motor_t *motor, float voltage);

/**
 * @brief Get current shaft angle
 *
 * @param motor Motor handle
 * @return float Current shaft angle in radians
 */
float bldc_motor_get_angle(bldc_motor_t *motor);

/**
 * @brief Get current shaft velocity
 *
 * @param motor Motor handle
 * @return float Current velocity in rad/s
 */
float bldc_motor_get_velocity(bldc_motor_t *motor);

/**
 * @brief Main FOC loop - call this as fast as possible
 *
 * @param motor Motor handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t bldc_motor_loop_foc(bldc_motor_t *motor);

/**
 * @brief Motion control loop - call this after loop_foc
 *
 * @param motor Motor handle
 * @param target Target value (angle or velocity depending on mode)
 * @return esp_err_t ESP_OK on success
 */
esp_err_t bldc_motor_move(bldc_motor_t *motor, float target);

/**
 * @brief Set PWM duty cycles directly (for testing)
 *
 * @param motor Motor handle
 * @param duty_a Phase A duty cycle (0.0 - 1.0)
 * @param duty_b Phase B duty cycle (0.0 - 1.0)
 * @param duty_c Phase C duty cycle (0.0 - 1.0)
 */
void bldc_motor_set_pwm(bldc_motor_t *motor, float duty_a, float duty_b, float duty_c);

#ifdef __cplusplus
}
#endif
