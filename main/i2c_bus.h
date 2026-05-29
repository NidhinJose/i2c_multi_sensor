/**
 * @file i2c_bus.h / i2c_bus.c
 * @brief One-time I2C master bus initialisation helper.
 *        Uses the ESP-IDF v5.x i2c_master driver.
 */

#pragma once
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define I2C_PORT    I2C_NUM_0
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22
#define I2C_SPEED   400000   /* Hz — fast mode */

/**
 * @brief Create and configure the I2C master bus.
 * @param out_handle  Output handle (pass to sensor init functions).
 * @return ESP_OK on success.
 */
esp_err_t i2c_bus_init(i2c_master_bus_handle_t *out_handle);

#ifdef __cplusplus
}
#endif
