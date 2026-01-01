/*
 * FOC (Field Oriented Control) Algorithm Implementation
 */

#include <math.h>
#include "foc.h"

float foc_normalize_angle(float angle)
{
    float a = fmodf(angle, M_2PI);
    return a >= 0 ? a : (a + M_2PI);
}

float foc_electrical_angle(float mechanical_angle, int pole_pairs)
{
    return foc_normalize_angle(mechanical_angle * pole_pairs);
}

// Fast sine approximation using Taylor series (accurate for -PI to PI)
float foc_fast_sin(float x)
{
    // Normalize to -PI to PI
    x = fmodf(x, M_2PI);
    if (x > M_PI) x -= M_2PI;
    if (x < -M_PI) x += M_2PI;

    // Taylor series: sin(x) ≈ x - x³/6 + x⁵/120
    float x2 = x * x;
    float x3 = x2 * x;
    float x5 = x3 * x2;
    return x - x3 / 6.0f + x5 / 120.0f;
}

float foc_fast_cos(float x)
{
    return foc_fast_sin(x + M_PI / 2.0f);
}

void foc_clarke_transform(const foc_abc_t *abc, foc_ab_t *ab)
{
    // Clarke transform (power-invariant form):
    // alpha = (2*a - b - c) / 3
    // beta = (b - c) / sqrt(3)
    //
    // Simplified form assuming balanced system (a + b + c = 0):
    // alpha = a
    // beta = (a + 2*b) / sqrt(3)

    ab->alpha = abc->a;
    ab->beta = M_1_SQRT3 * (abc->a + 2.0f * abc->b);
}

void foc_inverse_clarke(const foc_ab_t *ab, foc_abc_t *abc)
{
    // Inverse Clarke transform:
    // a = alpha
    // b = -0.5*alpha + sqrt(3)/2*beta
    // c = -0.5*alpha - sqrt(3)/2*beta

    abc->a = ab->alpha;
    abc->b = -0.5f * ab->alpha + 0.5f * M_SQRT3 * ab->beta;
    abc->c = -0.5f * ab->alpha - 0.5f * M_SQRT3 * ab->beta;
}

void foc_park_transform(const foc_ab_t *ab, float angle, foc_dq_t *dq)
{
    // Park transform:
    // d = alpha*cos(theta) + beta*sin(theta)
    // q = -alpha*sin(theta) + beta*cos(theta)

    float sin_a = sinf(angle);
    float cos_a = cosf(angle);

    dq->d = ab->alpha * cos_a + ab->beta * sin_a;
    dq->q = -ab->alpha * sin_a + ab->beta * cos_a;
}

void foc_inverse_park(const foc_dq_t *dq, float angle, foc_ab_t *ab)
{
    // Inverse Park transform:
    // alpha = d*cos(theta) - q*sin(theta)
    // beta = d*sin(theta) + q*cos(theta)

    float sin_a = sinf(angle);
    float cos_a = cosf(angle);

    ab->alpha = dq->d * cos_a - dq->q * sin_a;
    ab->beta = dq->d * sin_a + dq->q * cos_a;
}

void foc_svpwm(const foc_ab_t *ab, float voltage_limit, foc_pwm_t *pwm)
{
    // Space Vector PWM implementation
    // Reference: https://www.ti.com/lit/an/bpra073/bpra073.pdf

    float u_alpha = ab->alpha;
    float u_beta = ab->beta;

    // Calculate the three-phase reference voltages
    float u_a = u_alpha;
    float u_b = -0.5f * u_alpha + M_SQRT3 * 0.5f * u_beta;
    float u_c = -0.5f * u_alpha - M_SQRT3 * 0.5f * u_beta;

    // Find min and max
    float u_min = u_a;
    float u_max = u_a;
    if (u_b < u_min) u_min = u_b;
    if (u_c < u_min) u_min = u_c;
    if (u_b > u_max) u_max = u_b;
    if (u_c > u_max) u_max = u_c;

    // Calculate center offset (zero-sequence injection)
    float u_offset = -(u_max + u_min) / 2.0f;

    // Apply offset and normalize to [0, 1]
    float half_voltage = voltage_limit / 2.0f;

    pwm->duty_a = (u_a + u_offset) / voltage_limit + 0.5f;
    pwm->duty_b = (u_b + u_offset) / voltage_limit + 0.5f;
    pwm->duty_c = (u_c + u_offset) / voltage_limit + 0.5f;

    // Clamp duty cycles to [0, 1]
    if (pwm->duty_a < 0.0f) pwm->duty_a = 0.0f;
    if (pwm->duty_a > 1.0f) pwm->duty_a = 1.0f;
    if (pwm->duty_b < 0.0f) pwm->duty_b = 0.0f;
    if (pwm->duty_b > 1.0f) pwm->duty_b = 1.0f;
    if (pwm->duty_c < 0.0f) pwm->duty_c = 0.0f;
    if (pwm->duty_c > 1.0f) pwm->duty_c = 1.0f;
}

void foc_set_voltage_dq(float uq, float ud, float angle, float voltage_limit, foc_pwm_t *pwm)
{
    // Set DQ voltages and convert to PWM
    foc_dq_t dq = {.d = ud, .q = uq};
    foc_ab_t ab;

    // Inverse Park transform
    foc_inverse_park(&dq, angle, &ab);

    // Apply SVPWM
    foc_svpwm(&ab, voltage_limit, pwm);
}

void foc_sinusoidal_pwm(float angle, float voltage, float voltage_limit, foc_pwm_t *pwm)
{
    // Simple sinusoidal PWM (SPWM)
    // Generate three-phase sinusoidal signals 120° apart

    float norm_voltage = voltage / voltage_limit;
    if (norm_voltage > 1.0f) norm_voltage = 1.0f;

    // Generate three-phase sine waves
    float sin_a = sinf(angle);
    float sin_b = sinf(angle - M_2PI / 3.0f);
    float sin_c = sinf(angle + M_2PI / 3.0f);

    // Convert to duty cycles (0.5 center, ±0.5 amplitude)
    pwm->duty_a = 0.5f + 0.5f * norm_voltage * sin_a;
    pwm->duty_b = 0.5f + 0.5f * norm_voltage * sin_b;
    pwm->duty_c = 0.5f + 0.5f * norm_voltage * sin_c;

    // Clamp
    if (pwm->duty_a < 0.0f) pwm->duty_a = 0.0f;
    if (pwm->duty_a > 1.0f) pwm->duty_a = 1.0f;
    if (pwm->duty_b < 0.0f) pwm->duty_b = 0.0f;
    if (pwm->duty_b > 1.0f) pwm->duty_b = 1.0f;
    if (pwm->duty_c < 0.0f) pwm->duty_c = 0.0f;
    if (pwm->duty_c > 1.0f) pwm->duty_c = 1.0f;
}
