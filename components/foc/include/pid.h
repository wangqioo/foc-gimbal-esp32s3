/*
 * PID Controller with Low-Pass Filter
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Low-pass filter structure
 */
typedef struct {
    float Tf;           // Filter time constant
    float prev_output;  // Previous output
    int64_t prev_time_us;
} lpf_t;

/**
 * @brief PID controller structure
 */
typedef struct {
    float P;            // Proportional gain
    float I;            // Integral gain
    float D;            // Derivative gain

    float output_ramp;  // Output rate limit (units/second), 0 = disabled
    float limit;        // Output limit

    float integral;     // Integral accumulator
    float prev_error;   // Previous error for derivative
    float prev_output;  // Previous output for ramping

    int64_t prev_time_us;  // Previous timestamp

    lpf_t lpf;          // Low-pass filter for derivative
} pid_controller_t;

/**
 * @brief Initialize low-pass filter
 *
 * @param lpf Filter structure
 * @param Tf Time constant in seconds
 */
void lpf_init(lpf_t *lpf, float Tf);

/**
 * @brief Apply low-pass filter
 *
 * @param lpf Filter structure
 * @param input Input value
 * @param dt Time step in seconds
 * @return float Filtered output
 */
float lpf_apply(lpf_t *lpf, float input, float dt);

/**
 * @brief Initialize PID controller
 *
 * @param pid PID controller structure
 * @param P Proportional gain
 * @param I Integral gain
 * @param D Derivative gain
 * @param limit Output limit
 * @param output_ramp Output rate limit (0 = disabled)
 * @param lpf_Tf Low-pass filter time constant for derivative (0 = disabled)
 */
void pid_init(pid_controller_t *pid, float P, float I, float D,
              float limit, float output_ramp, float lpf_Tf);

/**
 * @brief Reset PID controller state
 *
 * @param pid PID controller structure
 */
void pid_reset(pid_controller_t *pid);

/**
 * @brief Calculate PID output
 *
 * @param pid PID controller structure
 * @param error Current error (setpoint - measurement)
 * @return float Controller output
 */
float pid_compute(pid_controller_t *pid, float error);

/**
 * @brief Set PID gains
 *
 * @param pid PID controller structure
 * @param P Proportional gain
 * @param I Integral gain
 * @param D Derivative gain
 */
void pid_set_gains(pid_controller_t *pid, float P, float I, float D);

/**
 * @brief Set output limit
 *
 * @param pid PID controller structure
 * @param limit Output limit
 */
void pid_set_limit(pid_controller_t *pid, float limit);

/**
 * @brief Set output ramp rate
 *
 * @param pid PID controller structure
 * @param ramp Output rate limit (units/second)
 */
void pid_set_ramp(pid_controller_t *pid, float ramp);

#ifdef __cplusplus
}
#endif
