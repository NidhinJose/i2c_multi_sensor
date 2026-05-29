/**
 * @file bme280_driver.h
 * @brief Minimal BME280 driver — normal mode, forced oversampling,
 *        compensation formulas from Bosch datasheet §4.2.3.
 */

#pragma once
#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BME280_I2C_ADDR_LOW  0x76   /* SDO = GND */
#define BME280_I2C_ADDR_HIGH 0x77   /* SDO = VCC */

typedef struct bme280_dev *bme280_handle_t;

typedef struct {
    float temperature;   /**< °C  */
    float pressure;      /**< Pa  */
    float humidity;      /**< %RH */
} bme280_data_t;

/**
 * @brief Probe, configure, and register a BME280 on the bus.
 * @param bus       Master bus handle.
 * @param addr      I2C address (0x76 or 0x77).
 * @param out_dev   Output device handle.
 * @return ESP_OK on success.
 */
esp_err_t bme280_init(i2c_master_bus_handle_t bus,
                      uint8_t addr,
                      bme280_handle_t *out_dev);

/**
 * @brief Trigger a forced measurement and read compensated values.
 * @param dev   Handle returned by bme280_init.
 * @param data  Output data structure.
 * @return ESP_OK on success.
 */
esp_err_t bme280_read(bme280_handle_t dev, bme280_data_t *data);

#ifdef __cplusplus
}
#endif
