/*
 * BLDC Motor Driver with FOC Control Implementation
 */

#include <string.h>
#include <math.h>
#include "bldc_motor.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BLDC_MOTOR";

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define M_2PI (2.0f * M_PI)

// Forward declarations
static esp_err_t init_mcpwm(bldc_motor_t *motor);
static void set_phase_voltage(bldc_motor_t *motor, float uq, float ud, float angle);

esp_err_t bldc_motor_init(bldc_motor_t *motor, const bldc_motor_config_t *config,
                          as5600_handle_t *encoder)
{
    if (motor == NULL || config == NULL || encoder == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(motor, 0, sizeof(bldc_motor_t));
    memcpy(&motor->config, config, sizeof(bldc_motor_config_t));
    motor->encoder = encoder;

    // Initialize MCPWM
    esp_err_t ret = init_mcpwm(motor);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize MCPWM: %s", esp_err_to_name(ret));
        return ret;
    }

    // Initialize PID controllers
    pid_init(&motor->pid_angle, config->pos_P, config->pos_I, config->pos_D,
             config->velocity_limit, 0, 0);

    pid_init(&motor->pid_velocity, config->vel_P, config->vel_I, config->vel_D,
             config->voltage_limit, config->vel_output_ramp, config->vel_lpf_Tf);

    // Initialize enable GPIO if specified
    if (config->pins.enable_gpio >= 0) {
        gpio_config_t io_conf = {
            .mode = GPIO_MODE_OUTPUT,
            .pin_bit_mask = 1ULL << config->pins.enable_gpio,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .pull_up_en = GPIO_PULLUP_DISABLE,
        };
        gpio_config(&io_conf);
        gpio_set_level(config->pins.enable_gpio, 0);  // Disabled initially
    }

    // Set defaults
    motor->mode = MOTOR_MODE_ANGLE;
    motor->sensor_direction = MOTOR_DIR_CW;
    motor->zero_electric_angle = 0.0f;
    motor->target_angle = 0.0f;
    motor->target_velocity = 0.0f;
    motor->target_voltage = 0.0f;
    motor->shaft_angle = 0.0f;
    motor->shaft_velocity = 0.0f;
    motor->prev_shaft_angle = 0.0f;
    motor->prev_time_us = esp_timer_get_time();
    motor->enabled = false;
    motor->initialized = true;

    ESP_LOGI(TAG, "BLDC motor initialized");
    return ESP_OK;
}

static esp_err_t init_mcpwm(bldc_motor_t *motor)
{
    // Create MCPWM timer
    mcpwm_timer_config_t timer_config = {
        .group_id = motor->config.mcpwm_group_id,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = BLDC_MCPWM_TIMER_RESOLUTION_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN,  // Center-aligned PWM
        .period_ticks = BLDC_MCPWM_PERIOD,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &motor->timer));

    // Create operators (one for each phase)
    mcpwm_operator_config_t operator_config = {
        .group_id = motor->config.mcpwm_group_id,
    };
    for (int i = 0; i < 3; i++) {
        ESP_ERROR_CHECK(mcpwm_new_operator(&operator_config, &motor->operators[i]));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(motor->operators[i], motor->timer));
    }

    // Create comparators
    mcpwm_comparator_config_t comparator_config = {
        .flags.update_cmp_on_tez = true,
        .flags.update_cmp_on_tep = true,
    };
    for (int i = 0; i < 3; i++) {
        ESP_ERROR_CHECK(mcpwm_new_comparator(motor->operators[i], &comparator_config,
                                              &motor->comparators[i]));
        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(motor->comparators[i], 0));
    }

    // Create generators
    int gpios[3] = {
        motor->config.pins.pwm_u_gpio,
        motor->config.pins.pwm_v_gpio,
        motor->config.pins.pwm_w_gpio,
    };

    mcpwm_generator_config_t generator_config = {};
    for (int i = 0; i < 3; i++) {
        generator_config.gen_gpio_num = gpios[i];
        ESP_ERROR_CHECK(mcpwm_new_generator(motor->operators[i], &generator_config,
                                             &motor->generators[i]));

        // Set generator actions for center-aligned PWM
        // On counting up, when counter = comparator, set output LOW
        // On counting down, when counter = comparator, set output HIGH
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(motor->generators[i],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, motor->comparators[i],
                                           MCPWM_GEN_ACTION_LOW)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(motor->generators[i],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, motor->comparators[i],
                                           MCPWM_GEN_ACTION_HIGH)));
    }

    // Enable and start timer
    ESP_ERROR_CHECK(mcpwm_timer_enable(motor->timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(motor->timer, MCPWM_TIMER_START_NO_STOP));

    return ESP_OK;
}

esp_err_t bldc_motor_deinit(bldc_motor_t *motor)
{
    if (motor == NULL || !motor->initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    // Disable motor first
    bldc_motor_disable(motor);

    // Stop timer
    mcpwm_timer_start_stop(motor->timer, MCPWM_TIMER_STOP_FULL);
    mcpwm_timer_disable(motor->timer);

    // Delete MCPWM resources
    for (int i = 0; i < 3; i++) {
        mcpwm_del_generator(motor->generators[i]);
        mcpwm_del_comparator(motor->comparators[i]);
        mcpwm_del_operator(motor->operators[i]);
    }
    mcpwm_del_timer(motor->timer);

    motor->initialized = false;
    ESP_LOGI(TAG, "BLDC motor deinitialized");
    return ESP_OK;
}

esp_err_t bldc_motor_init_foc(bldc_motor_t *motor)
{
    if (motor == NULL || !motor->initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Initializing FOC...");

    // Enable motor temporarily for calibration
    bldc_motor_enable(motor);

    // Apply voltage to align rotor to known position
    // Set voltage on phase A (electrical angle = 0)
    float calibration_voltage = motor->config.voltage_limit * 0.3f;

    for (int i = 0; i < 3; i++) {
        // Apply increasing voltage gradually
        float v = calibration_voltage * (i + 1) / 3.0f;
        set_phase_voltage(motor, v, 0, 0);  // Align to electrical angle 0
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    // Hold position and read encoder
    vTaskDelay(pdMS_TO_TICKS(500));

    // Read current encoder position
    as5600_update(motor->encoder);
    float init_angle = as5600_get_shaft_angle(motor->encoder);

    // Calculate zero electrical angle
    motor->zero_electric_angle = foc_electrical_angle(init_angle, motor->config.pole_pairs);

    // Determine sensor direction by applying a small positive voltage
    set_phase_voltage(motor, calibration_voltage, 0, M_PI / 2.0f);
    vTaskDelay(pdMS_TO_TICKS(500));

    as5600_update(motor->encoder);
    float moved_angle = as5600_get_shaft_angle(motor->encoder);

    if (moved_angle > init_angle) {
        motor->sensor_direction = MOTOR_DIR_CW;
    } else {
        motor->sensor_direction = MOTOR_DIR_CCW;
    }

    // Turn off voltage
    bldc_motor_set_pwm(motor, 0, 0, 0);

    // Update shaft angle and target
    motor->shaft_angle = as5600_get_shaft_angle(motor->encoder);
    motor->target_angle = motor->shaft_angle;
    motor->prev_shaft_angle = motor->shaft_angle;

    ESP_LOGI(TAG, "FOC initialized: zero_angle=%.3f, direction=%s",
             motor->zero_electric_angle,
             motor->sensor_direction == MOTOR_DIR_CW ? "CW" : "CCW");

    return ESP_OK;
}

esp_err_t bldc_motor_enable(bldc_motor_t *motor)
{
    if (motor == NULL || !motor->initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    if (motor->config.pins.enable_gpio >= 0) {
        gpio_set_level(motor->config.pins.enable_gpio, 1);
    }

    motor->enabled = true;
    ESP_LOGI(TAG, "Motor enabled");
    return ESP_OK;
}

esp_err_t bldc_motor_disable(bldc_motor_t *motor)
{
    if (motor == NULL || !motor->initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    // Set all PWM to 0
    bldc_motor_set_pwm(motor, 0, 0, 0);

    if (motor->config.pins.enable_gpio >= 0) {
        gpio_set_level(motor->config.pins.enable_gpio, 0);
    }

    motor->enabled = false;
    ESP_LOGI(TAG, "Motor disabled");
    return ESP_OK;
}

void bldc_motor_set_mode(bldc_motor_t *motor, motor_mode_t mode)
{
    if (motor != NULL) {
        motor->mode = mode;
        // Reset PID controllers when changing mode
        pid_reset(&motor->pid_angle);
        pid_reset(&motor->pid_velocity);
    }
}

void bldc_motor_set_target_angle(bldc_motor_t *motor, float angle)
{
    if (motor != NULL) {
        motor->target_angle = angle;
    }
}

void bldc_motor_set_target_velocity(bldc_motor_t *motor, float velocity)
{
    if (motor != NULL) {
        motor->target_velocity = velocity;
    }
}

void bldc_motor_set_target_voltage(bldc_motor_t *motor, float voltage)
{
    if (motor != NULL) {
        motor->target_voltage = voltage;
    }
}

float bldc_motor_get_angle(bldc_motor_t *motor)
{
    if (motor != NULL) {
        return motor->shaft_angle;
    }
    return 0.0f;
}

float bldc_motor_get_velocity(bldc_motor_t *motor)
{
    if (motor != NULL) {
        return motor->shaft_velocity;
    }
    return 0.0f;
}

void bldc_motor_set_pwm(bldc_motor_t *motor, float duty_a, float duty_b, float duty_c)
{
    if (motor == NULL || !motor->initialized) {
        return;
    }

    // Convert duty cycle to compare value
    uint32_t cmp_a = (uint32_t)(duty_a * BLDC_MCPWM_PERIOD);
    uint32_t cmp_b = (uint32_t)(duty_b * BLDC_MCPWM_PERIOD);
    uint32_t cmp_c = (uint32_t)(duty_c * BLDC_MCPWM_PERIOD);

    mcpwm_comparator_set_compare_value(motor->comparators[0], cmp_a);
    mcpwm_comparator_set_compare_value(motor->comparators[1], cmp_b);
    mcpwm_comparator_set_compare_value(motor->comparators[2], cmp_c);
}

static void set_phase_voltage(bldc_motor_t *motor, float uq, float ud, float angle)
{
    foc_pwm_t pwm;
    foc_set_voltage_dq(uq, ud, angle, motor->config.voltage_supply, &pwm);
    bldc_motor_set_pwm(motor, pwm.duty_a, pwm.duty_b, pwm.duty_c);
}

esp_err_t bldc_motor_loop_foc(bldc_motor_t *motor)
{
    if (motor == NULL || !motor->initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    // Update encoder
    esp_err_t ret = as5600_update(motor->encoder);
    if (ret != ESP_OK) {
        return ret;
    }

    // Get current shaft angle
    motor->shaft_angle = as5600_get_shaft_angle(motor->encoder);

    // Calculate velocity
    int64_t now_us = esp_timer_get_time();
    float dt = (now_us - motor->prev_time_us) * 1e-6f;
    motor->prev_time_us = now_us;

    if (dt > 0.0f && dt < 0.5f) {
        motor->shaft_velocity = (motor->shaft_angle - motor->prev_shaft_angle) / dt;
    }
    motor->prev_shaft_angle = motor->shaft_angle;

    // Calculate electrical angle
    float electrical_angle = foc_electrical_angle(
        motor->shaft_angle * motor->sensor_direction,
        motor->config.pole_pairs
    );
    electrical_angle = foc_normalize_angle(electrical_angle - motor->zero_electric_angle);

    // Apply voltage based on control mode
    if (!motor->enabled || motor->mode == MOTOR_MODE_DISABLED) {
        bldc_motor_set_pwm(motor, 0, 0, 0);
        return ESP_OK;
    }

    float uq = 0.0f;
    float ud = 0.0f;

    switch (motor->mode) {
        case MOTOR_MODE_VOLTAGE:
            uq = motor->target_voltage;
            break;

        case MOTOR_MODE_VELOCITY: {
            float velocity_error = motor->target_velocity - motor->shaft_velocity;
            uq = pid_compute(&motor->pid_velocity, velocity_error);
            break;
        }

        case MOTOR_MODE_ANGLE: {
            // Cascaded control: angle -> velocity -> voltage
            float angle_error = motor->target_angle - motor->shaft_angle;
            float target_vel = pid_compute(&motor->pid_angle, angle_error);

            // Limit velocity
            if (target_vel > motor->config.velocity_limit) {
                target_vel = motor->config.velocity_limit;
            }
            if (target_vel < -motor->config.velocity_limit) {
                target_vel = -motor->config.velocity_limit;
            }

            float velocity_error = target_vel - motor->shaft_velocity;
            uq = pid_compute(&motor->pid_velocity, velocity_error);
            break;
        }

        default:
            break;
    }

    // Limit voltage
    if (uq > motor->config.voltage_limit) uq = motor->config.voltage_limit;
    if (uq < -motor->config.voltage_limit) uq = -motor->config.voltage_limit;

    // Apply FOC
    set_phase_voltage(motor, uq, ud, electrical_angle);

    return ESP_OK;
}

esp_err_t bldc_motor_move(bldc_motor_t *motor, float target)
{
    if (motor == NULL || !motor->initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    switch (motor->mode) {
        case MOTOR_MODE_VOLTAGE:
            motor->target_voltage = target;
            break;
        case MOTOR_MODE_VELOCITY:
            motor->target_velocity = target;
            break;
        case MOTOR_MODE_ANGLE:
            motor->target_angle = target;
            break;
        default:
            break;
    }

    return ESP_OK;
}
