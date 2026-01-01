/*
 * AS5600 Magnetic Rotary Encoder Driver for ESP-IDF
 */

#include <string.h>
#include <math.h>
#include "as5600.h"
#include "esp_log.h"

static const char *TAG = "AS5600";

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define M_2PI (2.0f * M_PI)

static esp_err_t as5600_read_reg16(as5600_handle_t *handle, uint8_t reg, uint16_t *value)
{
    uint8_t data[2];
    esp_err_t ret;

    ret = i2c_master_transmit_receive(handle->dev_handle, &reg, 1, data, 2, 100);
    if (ret != ESP_OK) {
        return ret;
    }

    *value = ((uint16_t)data[0] << 8) | data[1];
    return ESP_OK;
}

static esp_err_t as5600_read_reg8(as5600_handle_t *handle, uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(handle->dev_handle, &reg, 1, value, 1, 100);
}

esp_err_t as5600_init(const as5600_config_t *config, as5600_handle_t *handle)
{
    if (config == NULL || handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(handle, 0, sizeof(as5600_handle_t));

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AS5600_I2C_ADDR,
        .scl_speed_hz = config->scl_speed_hz ? config->scl_speed_hz : 400000,
    };

    esp_err_t ret = i2c_master_bus_add_device(config->bus_handle, &dev_config, &handle->dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add I2C device: %s", esp_err_to_name(ret));
        return ret;
    }

    // Read initial angle to initialize prev_raw_angle
    uint16_t raw_angle;
    ret = as5600_read_raw_angle(handle, &raw_angle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read initial angle: %s", esp_err_to_name(ret));
        i2c_master_bus_rm_device(handle->dev_handle);
        return ret;
    }

    handle->prev_raw_angle = raw_angle;
    handle->full_rotations = 0;
    handle->angle_offset = 0.0f;
    handle->initialized = true;

    ESP_LOGI(TAG, "AS5600 initialized, initial angle: %d", raw_angle);
    return ESP_OK;
}

esp_err_t as5600_deinit(as5600_handle_t *handle)
{
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = i2c_master_bus_rm_device(handle->dev_handle);
    handle->initialized = false;
    return ret;
}

esp_err_t as5600_read_raw_angle(as5600_handle_t *handle, uint16_t *raw_angle)
{
    if (handle == NULL || raw_angle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t value;
    esp_err_t ret = as5600_read_reg16(handle, AS5600_REG_RAW_ANGLE_H, &value);
    if (ret != ESP_OK) {
        return ret;
    }

    *raw_angle = value & 0x0FFF;  // 12-bit value
    return ESP_OK;
}

esp_err_t as5600_read_angle_rad(as5600_handle_t *handle, float *angle)
{
    if (handle == NULL || angle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t raw_angle;
    esp_err_t ret = as5600_read_raw_angle(handle, &raw_angle);
    if (ret != ESP_OK) {
        return ret;
    }

    *angle = ((float)raw_angle / AS5600_RESOLUTION) * M_2PI;
    return ESP_OK;
}

esp_err_t as5600_update(as5600_handle_t *handle)
{
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t raw_angle;
    esp_err_t ret = as5600_read_raw_angle(handle, &raw_angle);
    if (ret != ESP_OK) {
        return ret;
    }

    // Detect full rotations (crossing 0/4095 boundary)
    int16_t delta = (int16_t)raw_angle - (int16_t)handle->prev_raw_angle;

    // If delta is large negative, we crossed from low to high (CCW rotation)
    if (delta < -2048) {
        handle->full_rotations++;
    }
    // If delta is large positive, we crossed from high to low (CW rotation)
    else if (delta > 2048) {
        handle->full_rotations--;
    }

    handle->prev_raw_angle = raw_angle;
    return ESP_OK;
}

esp_err_t as5600_read_full_angle_rad(as5600_handle_t *handle, float *angle)
{
    if (handle == NULL || angle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    // First update to track rotations
    esp_err_t ret = as5600_update(handle);
    if (ret != ESP_OK) {
        return ret;
    }

    // Calculate full angle including rotations
    float single_angle = ((float)handle->prev_raw_angle / AS5600_RESOLUTION) * M_2PI;
    *angle = single_angle + (handle->full_rotations * M_2PI) - handle->angle_offset;

    return ESP_OK;
}

float as5600_get_shaft_angle(as5600_handle_t *handle)
{
    if (handle == NULL || !handle->initialized) {
        return 0.0f;
    }

    float single_angle = ((float)handle->prev_raw_angle / AS5600_RESOLUTION) * M_2PI;
    return single_angle + (handle->full_rotations * M_2PI) - handle->angle_offset;
}

void as5600_set_offset(as5600_handle_t *handle, float offset)
{
    if (handle != NULL) {
        handle->angle_offset = offset;
    }
}

esp_err_t as5600_read_status(as5600_handle_t *handle, uint8_t *status)
{
    if (handle == NULL || status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    return as5600_read_reg8(handle, AS5600_REG_STATUS, status);
}

bool as5600_magnet_detected(as5600_handle_t *handle)
{
    if (handle == NULL || !handle->initialized) {
        return false;
    }

    uint8_t status;
    if (as5600_read_status(handle, &status) != ESP_OK) {
        return false;
    }

    // Bit 5 (MD) indicates magnet detected
    return (status & 0x20) != 0;
}
