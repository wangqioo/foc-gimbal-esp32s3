/*
 * FOC Gimbal Controller - Main Application
 * ESP-IDF port of Arduino SimpleFOC dual-axis gimbal controller
 *
 * Controls two BLDC motors with AS5600 magnetic encoders
 * using FOC (Field Oriented Control) with SVPWM modulation.
 *
 * Motor Mapping:
 *   Motor A = 横轴 (Pan/Horizontal)  - PWM: GPIO 4,5,6  EN: GPIO 7
 *   Motor B = 竖轴 (Tilt/Vertical)   - PWM: GPIO 15,16,21  EN: GPIO 47
 *
 * Serial Commands:
 *   AP<angle>  - Set 横轴 target angle (radians)
 *   BP<angle>  - Set 竖轴 target angle (radians)
 *   RUN        - Start automatic oscillation mode
 *   FREE       - Disable motor control
 *   INIT       - Return motors to base position
 *   TEST       - Open-loop motor test (no encoder needed)
 *   HELP       - Show available commands
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "nvs_flash.h"

#include "as5600.h"
#include "foc.h"
#include "pid.h"
#include "bldc_motor.h"

static const char *TAG = "GIMBAL";

// Control modes
typedef enum {
    CTRL_MODE_RUN = 0,      // Automatic oscillation
    CTRL_MODE_SERIAL = 1,   // Serial control
    CTRL_MODE_FREE = 2,     // Motors free (disabled)
    CTRL_MODE_INIT = 3,     // Return to initial position
    CTRL_MODE_OPENLOOP = 4, // Open-loop test mode (no encoder)
    CTRL_MODE_FOC = 5,      // Closed-loop FOC position control
    CTRL_MODE_STEP = 6,     // Step mode: 90 degree steps with 0.5s pause
} control_mode_t;

// Global state
static control_mode_t g_control_mode = CTRL_MODE_OPENLOOP;  // Start in OPENLOOP test mode
static bool g_init_flag = true;
static bool g_encoder_ok = false;  // Flag to indicate if encoders are working

// Motor oscillation parameters (for RUN mode)
static float g_m1_angle __attribute__((unused)) = 0.785f;   // ±45 degrees in radians
static float g_m2_angle __attribute__((unused)) = 0.122f;   // ±7 degrees in radians
static float g_step __attribute__((unused)) = 0.001f;       // Step size per loop (speed)

// I2C bus handles
static i2c_master_bus_handle_t i2c_bus0 = NULL;
static i2c_master_bus_handle_t i2c_bus1 = NULL;

// Encoder handles
static as5600_handle_t encoder_a;
static as5600_handle_t encoder_b;

// Motor handles (for future use with bldc_motor library)
static bldc_motor_t motor_a __attribute__((unused));
static bldc_motor_t motor_b __attribute__((unused));

// Target angles (for RUN/SERIAL modes)
static float target_angle_a __attribute__((unused)) = 0.0f;
static float target_angle_b __attribute__((unused)) = 0.0f;
static float base_angle_a __attribute__((unused)) = 0.0f;
static float base_angle_b __attribute__((unused)) = 0.0f;
static float dir_a __attribute__((unused)) = 1.0f;
static float dir_b __attribute__((unused)) = 1.0f;

// Open-loop test variables
static float openloop_angle = 0.0f;

// Closed-loop FOC variables
static float zero_angle_a = 0.0f;  // Encoder zero offset for motor A
static float zero_angle_b = 0.0f;  // Encoder zero offset for motor B
static float foc_target_a = 0.0f;  // Target position for motor A (radians)
static float foc_target_b = 0.0f;  // Target position for motor B (radians)

// Step mode variables
static int step_count = 0;         // Current step number (0, 1, 2, 3...)
static int step_timer = 0;         // Timer for direction changes (counts 2ms loops)
static float step_direction = 1.0f; // Direction: 1.0 = forward, -1.0 = backward

#define STEP_DURATION 2500         // 5 seconds at 2ms per loop (500Hz)
#define STEP_SPEED 0.01f           // Speed = 1 (same as OPENLOOP mode)

// Serial command buffer
#define CMD_BUF_SIZE 64
static char cmd_buffer[CMD_BUF_SIZE];
static int cmd_index = 0;

// MCPWM handles for open-loop test
static mcpwm_timer_handle_t timer_a = NULL;
static mcpwm_oper_handle_t oper_a[3] = {NULL, NULL, NULL};
static mcpwm_cmpr_handle_t cmpr_a[3] = {NULL, NULL, NULL};
static mcpwm_gen_handle_t gen_a[3] = {NULL, NULL, NULL};

static mcpwm_timer_handle_t timer_b = NULL;
static mcpwm_oper_handle_t oper_b[3] = {NULL, NULL, NULL};
static mcpwm_cmpr_handle_t cmpr_b[3] = {NULL, NULL, NULL};
static mcpwm_gen_handle_t gen_b[3] = {NULL, NULL, NULL};

// Initialize simple MCPWM for open-loop test
static esp_err_t init_openloop_pwm(void)
{
    ESP_LOGI(TAG, "Initializing open-loop PWM...");

    // Motor A - MCPWM group 0
    mcpwm_timer_config_t timer_config_a = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = 10000000,  // 10MHz for higher resolution
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = 500,  // 20kHz PWM (10MHz / 500 = 20kHz)
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config_a, &timer_a));

    int pwm_pins_a[3] = {CONFIG_MOTOR_A_PWM_U_GPIO, CONFIG_MOTOR_A_PWM_V_GPIO, CONFIG_MOTOR_A_PWM_W_GPIO};

    for (int i = 0; i < 3; i++) {
        mcpwm_operator_config_t oper_config = {
            .group_id = 0,
        };
        ESP_ERROR_CHECK(mcpwm_new_operator(&oper_config, &oper_a[i]));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper_a[i], timer_a));

        mcpwm_comparator_config_t cmpr_config = {
            .flags.update_cmp_on_tez = true,
        };
        ESP_ERROR_CHECK(mcpwm_new_comparator(oper_a[i], &cmpr_config, &cmpr_a[i]));

        mcpwm_generator_config_t gen_config = {
            .gen_gpio_num = pwm_pins_a[i],
        };
        ESP_ERROR_CHECK(mcpwm_new_generator(oper_a[i], &gen_config, &gen_a[i]));

        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen_a[i],
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen_a[i],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmpr_a[i], MCPWM_GEN_ACTION_LOW)));

        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmpr_a[i], 250));  // 50% duty
    }

    ESP_ERROR_CHECK(mcpwm_timer_enable(timer_a));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer_a, MCPWM_TIMER_START_NO_STOP));

    // Motor B - MCPWM group 1
    mcpwm_timer_config_t timer_config_b = {
        .group_id = 1,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = 10000000,  // 10MHz for higher resolution
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = 500,  // 20kHz PWM (10MHz / 500 = 20kHz)
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config_b, &timer_b));

    int pwm_pins_b[3] = {CONFIG_MOTOR_B_PWM_U_GPIO, CONFIG_MOTOR_B_PWM_V_GPIO, CONFIG_MOTOR_B_PWM_W_GPIO};

    for (int i = 0; i < 3; i++) {
        mcpwm_operator_config_t oper_config = {
            .group_id = 1,
        };
        ESP_ERROR_CHECK(mcpwm_new_operator(&oper_config, &oper_b[i]));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper_b[i], timer_b));

        mcpwm_comparator_config_t cmpr_config = {
            .flags.update_cmp_on_tez = true,
        };
        ESP_ERROR_CHECK(mcpwm_new_comparator(oper_b[i], &cmpr_config, &cmpr_b[i]));

        mcpwm_generator_config_t gen_config = {
            .gen_gpio_num = pwm_pins_b[i],
        };
        ESP_ERROR_CHECK(mcpwm_new_generator(oper_b[i], &gen_config, &gen_b[i]));

        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen_b[i],
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen_b[i],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmpr_b[i], MCPWM_GEN_ACTION_LOW)));

        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmpr_b[i], 250));  // 50% duty
    }

    ESP_ERROR_CHECK(mcpwm_timer_enable(timer_b));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer_b, MCPWM_TIMER_START_NO_STOP));

    // Enable pins
    gpio_config_t en_config = {
        .pin_bit_mask = (1ULL << CONFIG_MOTOR_A_EN_GPIO) | (1ULL << CONFIG_MOTOR_B_EN_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&en_config);
    gpio_set_level(CONFIG_MOTOR_A_EN_GPIO, 1);  // Enable motor A
    gpio_set_level(CONFIG_MOTOR_B_EN_GPIO, 1);  // Enable motor B

    ESP_LOGI(TAG, "Open-loop PWM initialized");
    ESP_LOGI(TAG, "Motor A PWM: U=%d, V=%d, W=%d, EN=%d",
             CONFIG_MOTOR_A_PWM_U_GPIO, CONFIG_MOTOR_A_PWM_V_GPIO,
             CONFIG_MOTOR_A_PWM_W_GPIO, CONFIG_MOTOR_A_EN_GPIO);
    ESP_LOGI(TAG, "Motor B PWM: U=%d, V=%d, W=%d, EN=%d",
             CONFIG_MOTOR_B_PWM_U_GPIO, CONFIG_MOTOR_B_PWM_V_GPIO,
             CONFIG_MOTOR_B_PWM_W_GPIO, CONFIG_MOTOR_B_EN_GPIO);

    return ESP_OK;
}

// Set open-loop PWM for one motor (SVPWM-like)
// Period is 500 ticks at 20kHz
#define PWM_PERIOD 500
static void set_openloop_pwm(float angle, float voltage, mcpwm_cmpr_handle_t *cmpr)
{
    // Simple sinusoidal PWM
    float Ua = voltage * sinf(angle);
    float Ub = voltage * sinf(angle - 2.0944f);  // 120 degrees = 2*PI/3
    float Uc = voltage * sinf(angle + 2.0944f);

    // Convert to duty cycle (0-500)
    // Center at 250, scale by voltage factor
    float center = PWM_PERIOD / 2.0f;
    float scale = center * 0.8f;  // Leave 20% headroom
    uint32_t duty_a = (uint32_t)(center + Ua * scale);
    uint32_t duty_b = (uint32_t)(center + Ub * scale);
    uint32_t duty_c = (uint32_t)(center + Uc * scale);

    // Clamp values (5% to 95% of period)
    uint32_t min_duty = PWM_PERIOD / 20;
    uint32_t max_duty = PWM_PERIOD - min_duty;
    if (duty_a > max_duty) duty_a = max_duty;
    if (duty_a < min_duty) duty_a = min_duty;
    if (duty_b > max_duty) duty_b = max_duty;
    if (duty_b < min_duty) duty_b = min_duty;
    if (duty_c > max_duty) duty_c = max_duty;
    if (duty_c < min_duty) duty_c = min_duty;

    mcpwm_comparator_set_compare_value(cmpr[0], duty_a);
    mcpwm_comparator_set_compare_value(cmpr[1], duty_b);
    mcpwm_comparator_set_compare_value(cmpr[2], duty_c);
}

// Initialize I2C buses
static esp_err_t init_i2c(void)
{
    // I2C bus 0 for encoder A
    i2c_master_bus_config_t i2c0_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = CONFIG_I2C0_SCL_GPIO,
        .sda_io_num = CONFIG_I2C0_SDA_GPIO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c0_config, &i2c_bus0));

    // I2C bus 1 for encoder B
    i2c_master_bus_config_t i2c1_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_1,
        .scl_io_num = CONFIG_I2C1_SCL_GPIO,
        .sda_io_num = CONFIG_I2C1_SDA_GPIO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c1_config, &i2c_bus1));

    ESP_LOGI(TAG, "I2C buses initialized");
    ESP_LOGI(TAG, "I2C0: SDA=%d, SCL=%d", CONFIG_I2C0_SDA_GPIO, CONFIG_I2C0_SCL_GPIO);
    ESP_LOGI(TAG, "I2C1: SDA=%d, SCL=%d", CONFIG_I2C1_SDA_GPIO, CONFIG_I2C1_SCL_GPIO);
    return ESP_OK;
}

// Initialize encoders (non-fatal on failure)
static esp_err_t init_encoders(void)
{
    esp_err_t ret;
    int retry;

    // Use slower I2C speed (100kHz) for more reliable communication
    uint32_t i2c_speed = 100000;

    // Encoder A with retry
    as5600_config_t enc_config_a = {
        .bus_handle = i2c_bus0,
        .scl_speed_hz = i2c_speed,
    };

    for (retry = 0; retry < 3; retry++) {
        vTaskDelay(pdMS_TO_TICKS(100));  // Wait before retry
        ret = as5600_init(&enc_config_a, &encoder_a);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Encoder A initialized (attempt %d)", retry + 1);
            break;
        }
        ESP_LOGW(TAG, "Encoder A init attempt %d failed", retry + 1);
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Encoder A init failed after 3 attempts");
        g_encoder_ok = false;
        return ESP_OK;  // Non-fatal
    }

    // Encoder B with retry
    as5600_config_t enc_config_b = {
        .bus_handle = i2c_bus1,
        .scl_speed_hz = i2c_speed,
    };

    for (retry = 0; retry < 3; retry++) {
        vTaskDelay(pdMS_TO_TICKS(100));  // Wait before retry
        ret = as5600_init(&enc_config_b, &encoder_b);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Encoder B initialized (attempt %d)", retry + 1);
            break;
        }
        ESP_LOGW(TAG, "Encoder B init attempt %d failed", retry + 1);
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Encoder B init failed after 3 attempts");
        g_encoder_ok = false;
        return ESP_OK;  // Non-fatal
    }

    g_encoder_ok = true;
    ESP_LOGI(TAG, "Both encoders initialized successfully");
    return ESP_OK;
}

// Initialize UART for serial commands
static esp_err_t init_uart(void)
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uart_config));

    ESP_LOGI(TAG, "UART initialized");
    return ESP_OK;
}

// Parse and execute serial command
static void parse_command(const char *cmd)
{
    if (strncmp(cmd, "AP", 2) == 0) {
        float val = atof(cmd + 2);
        if (g_control_mode == CTRL_MODE_FOC) {
            foc_target_a = val;
            printf("横轴 target: %.3f rad (%.1f deg)\n", val, val * 180.0f / M_PI);
        } else {
            target_angle_a = val;
            g_control_mode = CTRL_MODE_SERIAL;
            printf("Motor A set to %.3f\n", val);
        }
    }
    else if (strncmp(cmd, "BP", 2) == 0) {
        float val = atof(cmd + 2);
        if (g_control_mode == CTRL_MODE_FOC) {
            foc_target_b = val;
            printf("竖轴 target: %.3f rad (%.1f deg)\n", val, val * 180.0f / M_PI);
        } else {
            target_angle_b = val;
            g_control_mode = CTRL_MODE_SERIAL;
            printf("Motor B set to %.3f\n", val);
        }
    }
    else if (strcmp(cmd, "FREE") == 0) {
        g_control_mode = CTRL_MODE_FREE;
        gpio_set_level(CONFIG_MOTOR_A_EN_GPIO, 0);
        gpio_set_level(CONFIG_MOTOR_B_EN_GPIO, 0);
        printf("Motors disabled.\n");
    }
    else if (strcmp(cmd, "RUN") == 0) {
        if (!g_encoder_ok) {
            printf("Error: Encoders not available. Use TEST for open-loop.\n");
        } else {
            g_control_mode = CTRL_MODE_RUN;
            printf("Back to run mode.\n");
        }
    }
    else if (strcmp(cmd, "TEST") == 0) {
        g_control_mode = CTRL_MODE_OPENLOOP;
        gpio_set_level(CONFIG_MOTOR_A_EN_GPIO, 1);
        gpio_set_level(CONFIG_MOTOR_B_EN_GPIO, 1);
        openloop_angle = 0.0f;
        printf("Open-loop test mode. Motors should rotate slowly.\n");
    }
    else if (strcmp(cmd, "FOC") == 0) {
        if (!g_encoder_ok) {
            printf("Error: Encoders not available for FOC mode.\n");
        } else {
            // Record current position as zero
            uint16_t raw_a, raw_b;
            as5600_read_raw_angle(&encoder_a, &raw_a);
            as5600_read_raw_angle(&encoder_b, &raw_b);
            zero_angle_a = (float)raw_a * 2.0f * M_PI / 4096.0f;
            zero_angle_b = (float)raw_b * 2.0f * M_PI / 4096.0f;
            foc_target_a = 0.0f;
            foc_target_b = 0.0f;

            g_control_mode = CTRL_MODE_FOC;
            gpio_set_level(CONFIG_MOTOR_A_EN_GPIO, 1);
            gpio_set_level(CONFIG_MOTOR_B_EN_GPIO, 1);
            printf("FOC mode. Motors locked at current position.\n");
            printf("Use AP/BP to set target angles.\n");
        }
    }
    else if (strcmp(cmd, "STEP") == 0) {
        // Note: STEP mode has been simplified/removed, redirect to TEST
        printf("STEP mode has been simplified. Use 'TEST' for open-loop rotation.\n");
        g_control_mode = CTRL_MODE_OPENLOOP;
        gpio_set_level(CONFIG_MOTOR_A_EN_GPIO, 1);
        gpio_set_level(CONFIG_MOTOR_B_EN_GPIO, 1);
        openloop_angle = 0.0f;
        printf("Open-loop test mode. Motors should rotate slowly.\n");
    }
    else if (strcmp(cmd, "INIT") == 0) {
        g_control_mode = CTRL_MODE_INIT;
        g_init_flag = true;
        printf("Initializing to base position.\n");
    }
    else if (strcmp(cmd, "HELP") == 0) {
        printf("\nAvailable commands:\n");
        printf("  FOC        - Closed-loop FOC position control\n");
        printf("  TEST       - Open-loop motor test (no encoder)\n");
        printf("  FREE       - Disable motors\n");
        printf("  AP <angle> - Set 横轴 target angle (radians)\n");
        printf("  BP <angle> - Set 竖轴 target angle (radians)\n");
        printf("  RUN        - Run motors in automatic mode\n");
        printf("  INIT       - Return to base position\n");
        printf("  HELP       - Show this help message\n\n");
        printf("Encoder status: %s\n", g_encoder_ok ? "OK" : "NOT DETECTED");
        printf("Current mode: %s\n",
            g_control_mode == CTRL_MODE_FOC ? "FOC" :
            g_control_mode == CTRL_MODE_OPENLOOP ? "OPENLOOP" :
            g_control_mode == CTRL_MODE_FREE ? "FREE" : "OTHER");
    }
    else {
        printf("Unknown command: %s (type HELP for commands)\n", cmd);
    }
}

// Process serial input
static void process_serial(void)
{
    uint8_t data;
    int len = uart_read_bytes(UART_NUM_0, &data, 1, 0);
    if (len > 0) {
        if (data == '\n' || data == '\r') {
            if (cmd_index > 0) {
                cmd_buffer[cmd_index] = '\0';
                parse_command(cmd_buffer);
                cmd_index = 0;
            }
        }
        else if (cmd_index < CMD_BUF_SIZE - 1) {
            cmd_buffer[cmd_index++] = data;
        }
    }
}

// Open-loop test task
static void openloop_task(void *arg)
{
    ESP_LOGI(TAG, "Open-loop test task started");

    float voltage = 0.3f;  // Low voltage for slow rotation
    int pole_pairs = CONFIG_MOTOR_A_POLE_PAIRS;
    int print_counter = 0;

    printf("\n*** FREE MODE - Manual Testing ***\n");
    printf("Motors disabled. Manually rotate to see encoder angles.\n");
    printf("Type 'TEST' to start motor, 'HELP' for commands.\n\n");

    while (1) {
        process_serial();

        if (g_control_mode == CTRL_MODE_OPENLOOP) {
            // Slowly increase electrical angle
            openloop_angle += 0.01f;  // Speed x1
            if (openloop_angle > 2.0f * M_PI) {
                openloop_angle -= 2.0f * M_PI;
            }

            // Only Motor A = 横轴 (Pan/Horizontal) rotating
            float elec_angle = openloop_angle * pole_pairs;
            set_openloop_pwm(elec_angle, voltage, cmpr_a);  // 横轴转
            // 竖轴停止
            for (int i = 0; i < 3; i++) {
                mcpwm_comparator_set_compare_value(cmpr_b[i], PWM_PERIOD / 2);
            }

        }

        else if (g_control_mode == CTRL_MODE_FOC) {
            // Closed-loop FOC position control
            if (g_encoder_ok) {
                // Read current encoder angles
                uint16_t raw_a, raw_b;
                as5600_read_raw_angle(&encoder_a, &raw_a);
                as5600_read_raw_angle(&encoder_b, &raw_b);

                // Convert to radians (0-4095 -> 0-2π)
                float mech_angle_a = (float)raw_a * 2.0f * M_PI / 4096.0f;
                float mech_angle_b = (float)raw_b * 2.0f * M_PI / 4096.0f;

                // Calculate position error
                float error_a = foc_target_a - (mech_angle_a - zero_angle_a);
                float error_b = foc_target_b - (mech_angle_b - zero_angle_b);

                // Normalize error to -π to π
                while (error_a > M_PI) error_a -= 2.0f * M_PI;
                while (error_a < -M_PI) error_a += 2.0f * M_PI;
                while (error_b > M_PI) error_b -= 2.0f * M_PI;
                while (error_b < -M_PI) error_b += 2.0f * M_PI;

                // Simple P controller for torque (voltage)
                float kp = 2.0f;  // Proportional gain
                float torque_a = kp * error_a;
                float torque_b = kp * error_b;

                // Limit torque/voltage
                float max_voltage = 0.5f;
                if (torque_a > max_voltage) torque_a = max_voltage;
                if (torque_a < -max_voltage) torque_a = -max_voltage;
                if (torque_b > max_voltage) torque_b = max_voltage;
                if (torque_b < -max_voltage) torque_b = -max_voltage;

                // Calculate electrical angle for FOC
                float elec_angle_a = mech_angle_a * pole_pairs;
                float elec_angle_b = mech_angle_b * pole_pairs;

                // Apply torque using FOC (q-axis voltage)
                // For positive torque, we lead the rotor by 90 electrical degrees
                float phase_a = elec_angle_a + (torque_a > 0 ? M_PI/2.0f : -M_PI/2.0f);
                float phase_b = elec_angle_b + (torque_b > 0 ? M_PI/2.0f : -M_PI/2.0f);

                set_openloop_pwm(phase_a, fabsf(torque_a), cmpr_a);
                set_openloop_pwm(phase_b, fabsf(torque_b), cmpr_b);
            }
        }
        else if (g_control_mode == CTRL_MODE_STEP) {
            // Step mode: forward 5s, backward 5s, repeat
            if (g_encoder_ok) {
                // Count timer
                step_timer++;
                if (step_timer >= STEP_DURATION) {
                    // Change direction
                    step_timer = 0;
                    step_direction *= -1.0f;
                    step_count++;
                    printf("Step %d: Direction %s\n", step_count,
                           step_direction > 0 ? "forward" : "backward");
                }

                // Simple open-loop rotation like OPENLOOP mode
                // Just increment/decrement the angle
                openloop_angle += STEP_SPEED * step_direction;

                // Wrap around
                if (openloop_angle > 2.0f * M_PI) {
                    openloop_angle -= 2.0f * M_PI;
                } else if (openloop_angle < 0.0f) {
                    openloop_angle += 2.0f * M_PI;
                }

                // Apply to motor A (横轴)
                float elec_angle_a = openloop_angle * pole_pairs;
                float voltage = 0.3f;  // Same voltage as OPENLOOP
                set_openloop_pwm(elec_angle_a, voltage, cmpr_a);

                // Motor B disabled in step mode
                for (int i = 0; i < 3; i++) {
                    mcpwm_comparator_set_compare_value(cmpr_b[i], PWM_PERIOD / 2);
                }
            }
        }
        else if (g_control_mode == CTRL_MODE_FREE) {
            // Set all PWM to 50% (motor coasts)
            for (int i = 0; i < 3; i++) {
                mcpwm_comparator_set_compare_value(cmpr_a[i], PWM_PERIOD / 2);
                mcpwm_comparator_set_compare_value(cmpr_b[i], PWM_PERIOD / 2);
            }
        }

        // Always print encoder angle every 200ms when encoders available
        print_counter++;
        if (print_counter >= 20 && g_encoder_ok) {
            print_counter = 0;
            uint16_t raw_a, raw_b;
            as5600_read_raw_angle(&encoder_a, &raw_a);
            as5600_read_raw_angle(&encoder_b, &raw_b);
            float deg_a = (float)raw_a * 360.0f / 4096.0f;
            float deg_b = (float)raw_b * 360.0f / 4096.0f;
            printf("横轴: %6.1f°  竖轴: %6.1f°\n", deg_a, deg_b);
        }

        // Variable delay based on mode
        if (g_control_mode == CTRL_MODE_FOC || g_control_mode == CTRL_MODE_STEP) {
            vTaskDelay(pdMS_TO_TICKS(2));  // 2ms for FOC/STEP (500Hz loop)
        } else {
            vTaskDelay(pdMS_TO_TICKS(10)); // 10ms for other modes
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "FOC Gimbal Controller Starting...");

    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize peripherals
    ESP_ERROR_CHECK(init_uart());
    ESP_ERROR_CHECK(init_i2c());
    init_encoders();  // Non-fatal
    ESP_ERROR_CHECK(init_openloop_pwm());

    printf("\n");
    printf("================================\n");
    printf("  FOC Gimbal Controller v1.0\n");
    printf("  ESP-IDF Port\n");
    printf("================================\n");
    printf("\nEncoder status: %s\n", g_encoder_ok ? "OK" : "NOT DETECTED");
    printf("\nStarting in OPENLOOP test mode - motors rotating.\n");
    printf("Type FREE to stop, HELP for commands.\n\n");

    // Enable motors and reset openloop angle for open-loop test
    openloop_angle = 0.0f;
    gpio_set_level(CONFIG_MOTOR_A_EN_GPIO, 1);
    gpio_set_level(CONFIG_MOTOR_B_EN_GPIO, 1);

    // Create open-loop test task (pin to CPU 0 to avoid starving IDLE1)
    xTaskCreatePinnedToCore(openloop_task, "openloop_task", 4096, NULL, 5, NULL, 0);
}
