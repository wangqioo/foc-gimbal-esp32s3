/*
 * PID Controller with Low-Pass Filter Implementation
 */

#include <string.h>
#include <math.h>
#include "esp_timer.h"
#include "pid.h"

void lpf_init(lpf_t *lpf, float Tf)
{
    lpf->Tf = Tf;
    lpf->prev_output = 0.0f;
    lpf->prev_time_us = esp_timer_get_time();
}

float lpf_apply(lpf_t *lpf, float input, float dt)
{
    if (lpf->Tf <= 0.0f || dt <= 0.0f) {
        lpf->prev_output = input;
        return input;
    }

    // First-order IIR low-pass filter
    // y[n] = alpha * x[n] + (1 - alpha) * y[n-1]
    // where alpha = dt / (Tf + dt)
    float alpha = dt / (lpf->Tf + dt);
    lpf->prev_output = alpha * input + (1.0f - alpha) * lpf->prev_output;

    return lpf->prev_output;
}

void pid_init(pid_controller_t *pid, float P, float I, float D,
              float limit, float output_ramp, float lpf_Tf)
{
    memset(pid, 0, sizeof(pid_controller_t));

    pid->P = P;
    pid->I = I;
    pid->D = D;
    pid->limit = limit;
    pid->output_ramp = output_ramp;

    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_output = 0.0f;
    pid->prev_time_us = esp_timer_get_time();

    lpf_init(&pid->lpf, lpf_Tf);
}

void pid_reset(pid_controller_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_output = 0.0f;
    pid->prev_time_us = esp_timer_get_time();
    pid->lpf.prev_output = 0.0f;
}

float pid_compute(pid_controller_t *pid, float error)
{
    // Calculate time step
    int64_t now_us = esp_timer_get_time();
    float dt = (now_us - pid->prev_time_us) * 1e-6f;  // Convert to seconds
    pid->prev_time_us = now_us;

    // Avoid division by zero and handle first call
    if (dt <= 0.0f || dt > 0.5f) {
        dt = 0.001f;  // Default to 1ms
    }

    // Proportional term
    float p_term = pid->P * error;

    // Integral term with anti-windup
    pid->integral += pid->I * error * dt;

    // Clamp integral to prevent windup
    if (pid->limit > 0.0f) {
        if (pid->integral > pid->limit) pid->integral = pid->limit;
        if (pid->integral < -pid->limit) pid->integral = -pid->limit;
    }

    // Derivative term
    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    // Apply low-pass filter to derivative
    float d_filtered = lpf_apply(&pid->lpf, derivative, dt);
    float d_term = pid->D * d_filtered;

    // Calculate output
    float output = p_term + pid->integral + d_term;

    // Apply output limit
    if (pid->limit > 0.0f) {
        if (output > pid->limit) output = pid->limit;
        if (output < -pid->limit) output = -pid->limit;
    }

    // Apply output ramp (rate limiting)
    if (pid->output_ramp > 0.0f) {
        float max_change = pid->output_ramp * dt;
        float delta = output - pid->prev_output;

        if (delta > max_change) {
            output = pid->prev_output + max_change;
        } else if (delta < -max_change) {
            output = pid->prev_output - max_change;
        }
    }

    pid->prev_output = output;
    return output;
}

void pid_set_gains(pid_controller_t *pid, float P, float I, float D)
{
    pid->P = P;
    pid->I = I;
    pid->D = D;
}

void pid_set_limit(pid_controller_t *pid, float limit)
{
    pid->limit = limit;
}

void pid_set_ramp(pid_controller_t *pid, float ramp)
{
    pid->output_ramp = ramp;
}
