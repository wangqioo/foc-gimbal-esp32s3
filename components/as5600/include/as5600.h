/*
 * AS5600 Magnetic Rotary Encoder Driver for ESP-IDF
 * 12-bit absolute position sensor via I2C
 */

#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AS5600_I2C_ADDR         0x36

/* AS5600 Register Map */
#define AS5600_REG_ZMCO         0x00
#define AS5600_REG_ZPOS_H       0x01
#define AS5600_REG_ZPOS_L       0x02
#define AS5600_REG_MPOS_H       0x03
#define AS5600_REG_MPOS_L       0x04
#define AS5600_REG_MANG_H       0x05
#define AS5600_REG_MANG_L       0x06
#define AS5600_REG_CONF_H       0x07
#define AS5600_REG_CONF_L       0x08
#define AS5600_REG_RAW_ANGLE_H  0x0C
#define AS5600_REG_RAW_ANGLE_L  0x0D
#define AS5600_REG_ANGLE_H      0x0E
#define AS5600_REG_ANGLE_L      0x0F
#define AS5600_REG_STATUS       0x0B
#define AS5600_REG_AGC          0x1A
#define AS5600_REG_MAGNITUDE_H  0x1B
#define AS5600_REG_MAGNITUDE_L  0x1C

/* Resolution: 12-bit = 4096 counts per revolution */
#define AS5600_RESOLUTION       4096
#define AS5600_CPR              4096

/**
 * @brief AS5600 sensor handle structure
 */
typedef struct {
    i2c_master_dev_handle_t dev_handle;
    int32_t full_rotations;         // Full rotation count (for multi-turn tracking)
    uint16_t prev_raw_angle;        // Previous raw angle for rotation detection
    float angle_offset;             // Angle offset for calibration
    bool initialized;
} as5600_handle_t;

/**
 * @brief AS5600 configuration structure
 */
typedef struct {
    i2c_master_bus_handle_t bus_handle;
    uint32_t scl_speed_hz;          // I2C clock speed (default 400000)
} as5600_config_t;

/**
 * @brief Initialize AS5600 sensor
 *
 * @param config Configuration parameters
 * @param handle Pointer to handle to be initialized
 * @return esp_err_t ESP_OK on success
 */
esp_err_t as5600_init(const as5600_config_t *config, as5600_handle_t *handle);

/**
 * @brief Deinitialize AS5600 sensor
 *
 * @param handle Sensor handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t as5600_deinit(as5600_handle_t *handle);

/**
 * @brief Read raw 12-bit angle value
 *
 * @param handle Sensor handle
 * @param raw_angle Pointer to store raw angle (0-4095)
 * @return esp_err_t ESP_OK on success
 */
esp_err_t as5600_read_raw_angle(as5600_handle_t *handle, uint16_t *raw_angle);

/**
 * @brief Read angle in radians (0 to 2*PI)
 *
 * @param handle Sensor handle
 * @param angle Pointer to store angle in radians
 * @return esp_err_t ESP_OK on success
 */
esp_err_t as5600_read_angle_rad(as5600_handle_t *handle, float *angle);

/**
 * @brief Read cumulative angle (multi-turn) in radians
 *
 * @param handle Sensor handle
 * @param angle Pointer to store cumulative angle in radians
 * @return esp_err_t ESP_OK on success
 */
esp_err_t as5600_read_full_angle_rad(as5600_handle_t *handle, float *angle);

/**
 * @brief Get shaft angle (cumulative angle accounting for full rotations)
 *
 * @param handle Sensor handle
 * @return float Shaft angle in radians
 */
float as5600_get_shaft_angle(as5600_handle_t *handle);

/**
 * @brief Update sensor reading (call this in main loop)
 *
 * @param handle Sensor handle
 * @return esp_err_t ESP_OK on success
 */
esp_err_t as5600_update(as5600_handle_t *handle);

/**
 * @brief Set zero position offset
 *
 * @param handle Sensor handle
 * @param offset Offset in radians
 */
void as5600_set_offset(as5600_handle_t *handle, float offset);

/**
 * @brief Read status register
 *
 * @param handle Sensor handle
 * @param status Pointer to store status byte
 * @return esp_err_t ESP_OK on success
 */
esp_err_t as5600_read_status(as5600_handle_t *handle, uint8_t *status);

/**
 * @brief Check if magnet is detected
 *
 * @param handle Sensor handle
 * @return true Magnet detected
 * @return false Magnet not detected
 */
bool as5600_magnet_detected(as5600_handle_t *handle);

#ifdef __cplusplus
}
#endif
