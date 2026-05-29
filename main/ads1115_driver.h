/**
 * @file ads1115_driver.h
 * @brief ADS1115 16-bit I2C ADC driver — single-shot and continuous modes.
 *
 * Datasheet: Texas Instruments SBAS444 (ADS111x)
 */

#pragma once
#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── I2C address (determined by ADDR pin) ──────────────────── */
#define ADS1115_I2C_ADDR_GND  0x48
#define ADS1115_I2C_ADDR_VDD  0x49
#define ADS1115_I2C_ADDR_SDA  0x4A
#define ADS1115_I2C_ADDR_SCL  0x4B

typedef struct ads1115_dev *ads1115_handle_t;

/** Input multiplexer configuration (single-ended vs differential) */
typedef enum {
    ADS1115_MUX_AIN0_AIN1 = 0,   /* differential */
    ADS1115_MUX_AIN0_AIN3 = 1,
    ADS1115_MUX_AIN1_AIN3 = 2,
    ADS1115_MUX_AIN2_AIN3 = 3,
    ADS1115_MUX_AIN0_GND  = 4,   /* single-ended */
    ADS1115_MUX_AIN1_GND  = 5,
    ADS1115_MUX_AIN2_GND  = 6,
    ADS1115_MUX_AIN3_GND  = 7,
} ads1115_mux_t;

/** Programmable gain amplifier setting */
typedef enum {
    ADS1115_PGA_6144 = 0,   /* ±6.144 V — 187.5 µV/LSB */
    ADS1115_PGA_4096 = 1,   /* ±4.096 V — 125 µV/LSB   */
    ADS1115_PGA_2048 = 2,   /* ±2.048 V — 62.5 µV/LSB  */
    ADS1115_PGA_1024 = 3,   /* ±1.024 V — 31.25 µV/LSB */
    ADS1115_PGA_512  = 4,   /* ±0.512 V — 15.6 µV/LSB  */
    ADS1115_PGA_256  = 5,   /* ±0.256 V — 7.8 µV/LSB   */
} ads1115_pga_t;

/**
 * @brief Initialise the ADS1115 and add it to the bus.
 * @param bus       Master bus handle.
 * @param addr      I2C address.
 * @param out_dev   Output device handle.
 */
esp_err_t ads1115_init(i2c_master_bus_handle_t bus,
                       uint8_t addr,
                       ads1115_handle_t *out_dev);

/**
 * @brief Perform a single-shot conversion on the selected channel.
 * @param dev   Handle from ads1115_init.
 * @param mux   Input channel / mux configuration.
 * @param raw   Output raw ADC value (signed 16-bit, two's complement).
 * @return ESP_OK on success.
 */
esp_err_t ads1115_read_single(ads1115_handle_t dev,
                              ads1115_mux_t mux,
                              int16_t *raw);

#ifdef __cplusplus
}
#endif
