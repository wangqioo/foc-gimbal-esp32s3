/*
 * FOC (Field Oriented Control) Algorithm Implementation
 * Includes Clarke/Park transforms and SVPWM
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define M_2PI       (2.0f * M_PI)
#define M_SQRT3     1.7320508075688772935f
#define M_1_SQRT3   0.5773502691896257645f
#define M_2_SQRT3   1.1547005383792515290f

/**
 * @brief DQ voltage structure (Park transform output)
 */
typedef struct {
    float d;    // Direct axis
    float q;    // Quadrature axis
} foc_dq_t;

/**
 * @brief Alpha-Beta voltage structure (Clarke transform output)
 */
typedef struct {
    float alpha;
    float beta;
} foc_ab_t;

/**
 * @brief Three-phase values structure
 */
typedef struct {
    float a;
    float b;
    float c;
} foc_abc_t;

/**
 * @brief SVPWM duty cycle output structure
 */
typedef struct {
    float duty_a;   // Phase A duty cycle (0.0 - 1.0)
    float duty_b;   // Phase B duty cycle (0.0 - 1.0)
    float duty_c;   // Phase C duty cycle (0.0 - 1.0)
} foc_pwm_t;

/**
 * @brief Normalize angle to [0, 2*PI) range
 *
 * @param angle Input angle in radians
 * @return float Normalized angle
 */
float foc_normalize_angle(float angle);

/**
 * @brief Calculate electrical angle from mechanical angle
 *
 * @param mechanical_angle Mechanical shaft angle in radians
 * @param pole_pairs Number of motor pole pairs
 * @return float Electrical angle in radians
 */
float foc_electrical_angle(float mechanical_angle, int pole_pairs);

/**
 * @brief Clarke transform: ABC -> Alpha-Beta
 *
 * @param abc Three-phase currents/voltages
 * @param ab Output alpha-beta values
 */
void foc_clarke_transform(const foc_abc_t *abc, foc_ab_t *ab);

/**
 * @brief Inverse Clarke transform: Alpha-Beta -> ABC
 *
 * @param ab Alpha-beta values
 * @param abc Output three-phase values
 */
void foc_inverse_clarke(const foc_ab_t *ab, foc_abc_t *abc);

/**
 * @brief Park transform: Alpha-Beta -> DQ
 *
 * @param ab Alpha-beta values
 * @param angle Electrical angle in radians
 * @param dq Output DQ values
 */
void foc_park_transform(const foc_ab_t *ab, float angle, foc_dq_t *dq);

/**
 * @brief Inverse Park transform: DQ -> Alpha-Beta
 *
 * @param dq DQ values
 * @param angle Electrical angle in radians
 * @param ab Output alpha-beta values
 */
void foc_inverse_park(const foc_dq_t *dq, float angle, foc_ab_t *ab);

/**
 * @brief Space Vector PWM modulation
 *
 * @param ab Alpha-beta voltages
 * @param voltage_limit Maximum voltage (DC bus voltage)
 * @param pwm Output PWM duty cycles
 */
void foc_svpwm(const foc_ab_t *ab, float voltage_limit, foc_pwm_t *pwm);

/**
 * @brief Set voltage in DQ reference frame (simplified FOC for voltage control)
 *
 * @param uq Q-axis voltage (torque producing)
 * @param ud D-axis voltage (field weakening, usually 0)
 * @param angle Electrical angle in radians
 * @param voltage_limit Maximum voltage
 * @param pwm Output PWM duty cycles
 */
void foc_set_voltage_dq(float uq, float ud, float angle, float voltage_limit, foc_pwm_t *pwm);

/**
 * @brief Sinusoidal PWM modulation (simpler alternative to SVPWM)
 *
 * @param angle Electrical angle in radians
 * @param voltage Desired voltage magnitude
 * @param voltage_limit Maximum voltage
 * @param pwm Output PWM duty cycles
 */
void foc_sinusoidal_pwm(float angle, float voltage, float voltage_limit, foc_pwm_t *pwm);

/**
 * @brief Fast sine approximation using Taylor series
 *
 * @param x Angle in radians
 * @return float Sine value
 */
float foc_fast_sin(float x);

/**
 * @brief Fast cosine approximation
 *
 * @param x Angle in radians
 * @return float Cosine value
 */
float foc_fast_cos(float x);

#ifdef __cplusplus
}
#endif
