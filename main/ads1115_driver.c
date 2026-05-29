/**
 * @file ads1115_driver.c
 * @brief ADS1115 register-level driver.
 *
 * Register layout:
 *   0x00 : Conversion register (16-bit, read-only after conversion)
 *   0x01 : Config register (16-bit, R/W)
 *   0x02 : Lo_thresh
 *   0x03 : Hi_thresh
 *
 * Config register bit field (MSB first):
 *   [15]    OS      — operational status / single-shot start
 *   [14:12] MUX     — input mux
 *   [11:9]  PGA     — gain
 *   [8]     MODE    — 0=continuous, 1=single-shot
 *   [7:5]   DR      — data rate (samples/s)
 *   [4]     COMP_MODE
 *   [3]     COMP_POL
 *   [2]     COMP_LAT
 *   [1:0]   COMP_QUE — 11 = disable comparator
 */

#include "ads1115_driver.h"
#include "i2c_bus.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>

static const char *TAG = "ADS1115";

struct ads1115_dev {
    i2c_master_dev_handle_t handle;
    ads1115_pga_t           pga;
};

/* ── Helpers ─────────────────────────────────────────────────── */

static esp_err_t write_reg16(struct ads1115_dev *d,
                              uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = { reg, (val >> 8) & 0xFF, val & 0xFF };
    return i2c_master_transmit(d->handle, buf, 3, 50);
}

static esp_err_t read_reg16(struct ads1115_dev *d,
                             uint8_t reg, uint16_t *out)
{
    uint8_t ptr = reg;
    uint8_t buf[2];
    esp_err_t ret = i2c_master_transmit(d->handle, &ptr, 1, 50);
    if (ret != ESP_OK) return ret;
    ret = i2c_master_receive(d->handle, buf, 2, 50);
    if (ret != ESP_OK) return ret;
    *out = (uint16_t)(buf[0] << 8 | buf[1]);
    return ESP_OK;
}

/* ── Public API ──────────────────────────────────────────────── */

esp_err_t ads1115_init(i2c_master_bus_handle_t bus,
                       uint8_t addr,
                       ads1115_handle_t *out_dev)
{
    struct ads1115_dev *d = calloc(1, sizeof(*d));
    if (!d) return ESP_ERR_NO_MEM;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = I2C_SPEED,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &d->handle));

    d->pga = ADS1115_PGA_4096;   /* default ±4.096 V */

    ESP_LOGI(TAG, "ADS1115 at 0x%02X ready", addr);
    *out_dev = d;
    return ESP_OK;
}

esp_err_t ads1115_read_single(ads1115_handle_t dev,
                              ads1115_mux_t mux,
                              int16_t *raw)
{
    struct ads1115_dev *d = (struct ads1115_dev *)dev;

    /*
     * Config word:
     *   OS=1    (start single conversion)
     *   MUX     (selected input)
     *   PGA     (selected gain)
     *   MODE=1  (single-shot)
     *   DR=100  (128 SPS)
     *   COMP_QUE=11 (disabled)
     */
    uint16_t config = 0x0003;               /* COMP_QUE disabled      */
    config |= (1u   << 15);                  /* OS: start conversion   */
    config |= ((uint16_t)mux  << 12);        /* MUX                    */
    config |= ((uint16_t)d->pga << 9);       /* PGA                    */
    config |= (1u   <<  8);                  /* MODE: single-shot      */
    config |= (4u   <<  5);                  /* DR: 128 SPS            */

    esp_err_t ret = write_reg16(d, 0x01, config);
    if (ret != ESP_OK) return ret;

    /* Poll OS bit until conversion complete (≤8 ms at 128 SPS) */
    uint16_t status;
    int tries = 20;
    do {
        vTaskDelay(pdMS_TO_TICKS(1));
        ret = read_reg16(d, 0x01, &status);
        if (ret != ESP_OK) return ret;
    } while (!(status & 0x8000) && --tries > 0);

    if (tries == 0) {
        ESP_LOGW(TAG, "Conversion timeout");
        return ESP_ERR_TIMEOUT;
    }

    uint16_t result;
    ret = read_reg16(d, 0x00, &result);
    if (ret != ESP_OK) return ret;

    *raw = (int16_t)result;
    return ESP_OK;
}
