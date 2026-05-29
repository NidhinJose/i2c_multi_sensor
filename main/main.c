/**
 * @file main.c
 * @brief I2C Multi-Sensor — reads BME280 (temp/pressure/humidity) and
 *        ADS1115 (4-channel 16-bit ADC) on the same I2C bus using the
 *        new ESP-IDF v5.x i2c_master driver.
 *
 * Board : ESP32 / ESP32-S3
 * IDF   : ESP-IDF v5.x (uses driver/i2c_master.h API)
 *
 * Wiring (3.3 V logic):
 *   SDA → GPIO21   SCL → GPIO22
 *   Both sensors share the same bus with pull-up resistors (4.7 kΩ).
 *
 * Addresses:
 *   BME280  → 0x76 (SDO=GND) or 0x77 (SDO=3V3)
 *   ADS1115 → 0x48 (ADDR=GND)
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/i2c_master.h"

#include "i2c_bus.h"
#include "bme280_driver.h"
#include "ads1115_driver.h"

static const char *TAG = "I2C_MAIN";

#define READ_INTERVAL_MS  2000

static void sensor_task(void *pvParameters)
{
    /* Initialise shared I2C bus */
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_bus_init(&bus));

    /* Register BME280 */
    bme280_handle_t bme;
    ESP_ERROR_CHECK(bme280_init(bus, BME280_I2C_ADDR_LOW, &bme));
    ESP_LOGI(TAG, "BME280 initialised");

    /* Register ADS1115 */
    ads1115_handle_t ads;
    ESP_ERROR_CHECK(ads1115_init(bus, ADS1115_I2C_ADDR_GND, &ads));
    ESP_LOGI(TAG, "ADS1115 initialised");

    while (1) {
        /* ── BME280 reading ── */
        bme280_data_t bme_data;
        esp_err_t ret = bme280_read(bme, &bme_data);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG,
                     "BME280 → T: %.2f°C  P: %.2f hPa  H: %.2f%%",
                     bme_data.temperature,
                     bme_data.pressure / 100.0f,
                     bme_data.humidity);
        } else {
            ESP_LOGW(TAG, "BME280 read error: %s", esp_err_to_name(ret));
        }

        /* ── ADS1115 — read all 4 single-ended channels ── */
        for (ads1115_mux_t ch = ADS1115_MUX_AIN0_GND;
             ch <= ADS1115_MUX_AIN3_GND; ch++) {

            int16_t raw;
            ret = ads1115_read_single(ads, ch, &raw);
            if (ret == ESP_OK) {
                /* PGA ±4.096 V → LSB = 125 µV */
                float voltage = raw * 0.000125f;
                ESP_LOGI(TAG, "ADS1115 CH%d → %6d raw  (%+.4f V)",
                         ch, raw, voltage);
            } else {
                ESP_LOGW(TAG, "ADS1115 CH%d error: %s",
                         ch, esp_err_to_name(ret));
            }
        }

        vTaskDelay(pdMS_TO_TICKS(READ_INTERVAL_MS));
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    xTaskCreate(sensor_task, "sensor_task", 8192, NULL, 5, NULL);
}
