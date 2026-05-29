/**
 * @file bme280_driver.c
 * @brief BME280 register-level driver (no external Bosch library).
 *
 * Register map reference: Bosch BME280 datasheet (BST-BME280-DS002)
 *   0x88–0x9F : trimming params (T, P)
 *   0xA1      : dig_H1
 *   0xD0      : chip_id (0x60)
 *   0xE0      : reset
 *   0xE1–0xE7 : trimming params (H)
 *   0xF2      : ctrl_hum
 *   0xF3      : status
 *   0xF4      : ctrl_meas
 *   0xF5      : config
 *   0xF7–0xFC : raw pressure + temperature
 *   0xFD–0xFE : raw humidity
 */

#include "bme280_driver.h"
#include "i2c_bus.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>
#include <string.h>

static const char *TAG = "BME280";

/* ── Register addresses ──────────────────────────────────────── */
#define BME280_REG_CHIP_ID    0xD0
#define BME280_REG_RESET      0xE0
#define BME280_REG_CTRL_HUM   0xF2
#define BME280_REG_STATUS     0xF3
#define BME280_REG_CTRL_MEAS  0xF4
#define BME280_REG_CONFIG     0xF5
#define BME280_REG_DATA_START 0xF7
#define BME280_CHIP_ID        0x60

/* ── Calibration data ─────────────────────────────────────────── */
typedef struct {
    /* Temperature */
    uint16_t dig_T1;
    int16_t  dig_T2, dig_T3;
    /* Pressure */
    uint16_t dig_P1;
    int16_t  dig_P2, dig_P3, dig_P4, dig_P5;
    int16_t  dig_P6, dig_P7, dig_P8, dig_P9;
    /* Humidity */
    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4, dig_H5;
    int8_t   dig_H6;
} bme280_calib_t;

struct bme280_dev {
    i2c_master_dev_handle_t handle;
    bme280_calib_t          calib;
    int32_t                 t_fine;  /* shared between T and P compensation */
};

/* ── Low-level register helpers ──────────────────────────────── */

static esp_err_t reg_write(struct bme280_dev *d, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(d->handle, buf, 2, 50);
}

static esp_err_t reg_read(struct bme280_dev *d,
                          uint8_t reg, uint8_t *out, size_t len)
{
    esp_err_t ret = i2c_master_transmit(d->handle, &reg, 1, 50);
    if (ret != ESP_OK) return ret;
    return i2c_master_receive(d->handle, out, len, 50);
}

/* ── Calibration load ────────────────────────────────────────── */

static esp_err_t load_calibration(struct bme280_dev *d)
{
    uint8_t buf[26];
    ESP_ERROR_CHECK(reg_read(d, 0x88, buf, 26));

    bme280_calib_t *c = &d->calib;
    c->dig_T1 = (uint16_t)(buf[1]  << 8 | buf[0]);
    c->dig_T2 = (int16_t )(buf[3]  << 8 | buf[2]);
    c->dig_T3 = (int16_t )(buf[5]  << 8 | buf[4]);
    c->dig_P1 = (uint16_t)(buf[7]  << 8 | buf[6]);
    c->dig_P2 = (int16_t )(buf[9]  << 8 | buf[8]);
    c->dig_P3 = (int16_t )(buf[11] << 8 | buf[10]);
    c->dig_P4 = (int16_t )(buf[13] << 8 | buf[12]);
    c->dig_P5 = (int16_t )(buf[15] << 8 | buf[14]);
    c->dig_P6 = (int16_t )(buf[17] << 8 | buf[16]);
    c->dig_P7 = (int16_t )(buf[19] << 8 | buf[18]);
    c->dig_P8 = (int16_t )(buf[21] << 8 | buf[20]);
    c->dig_P9 = (int16_t )(buf[23] << 8 | buf[22]);
    /* buf[24] = reserved */
    reg_read(d, 0xA1, &c->dig_H1, 1);

    uint8_t hbuf[7];
    reg_read(d, 0xE1, hbuf, 7);
    c->dig_H2 = (int16_t)(hbuf[1] << 8 | hbuf[0]);
    c->dig_H3 = hbuf[2];
    c->dig_H4 = (int16_t)((hbuf[3] << 4) | (hbuf[4] & 0x0F));
    c->dig_H5 = (int16_t)((hbuf[5] << 4) | (hbuf[4] >> 4));
    c->dig_H6 = (int8_t)hbuf[6];
    return ESP_OK;
}

/* ── Compensation formulas (from Bosch datasheet §4.2.3) ─────── */

static float compensate_temperature(struct bme280_dev *d, int32_t adc_T)
{
    bme280_calib_t *c = &d->calib;
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)c->dig_T1 << 1))) *
                    (int32_t)c->dig_T2) >> 11;
    int32_t var2 = (((((adc_T >> 4) - (int32_t)c->dig_T1) *
                      ((adc_T >> 4) - (int32_t)c->dig_T1)) >> 12) *
                    (int32_t)c->dig_T3) >> 14;
    d->t_fine = var1 + var2;
    return (float)((d->t_fine * 5 + 128) >> 8) / 100.0f;
}

static float compensate_pressure(struct bme280_dev *d, int32_t adc_P)
{
    bme280_calib_t *c = &d->calib;
    int64_t var1 = (int64_t)d->t_fine - 128000;
    int64_t var2 = var1 * var1 * (int64_t)c->dig_P6;
    var2 += (var1 * (int64_t)c->dig_P5) << 17;
    var2 += ((int64_t)c->dig_P4) << 35;
    var1  = ((var1 * var1 * (int64_t)c->dig_P3) >> 8) +
            ((var1 * (int64_t)c->dig_P2) << 12);
    var1  = (((int64_t)1 << 47) + var1) * (int64_t)c->dig_P1 >> 33;
    if (var1 == 0) return 0.0f;
    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = ((int64_t)c->dig_P9 * (p >> 13) * (p >> 13)) >> 25;
    var2 = ((int64_t)c->dig_P8 * p) >> 19;
    p = ((p + var1 + var2) >> 8) + ((int64_t)c->dig_P7 << 4);
    return (float)p / 256.0f;
}

static float compensate_humidity(struct bme280_dev *d, int32_t adc_H)
{
    bme280_calib_t *c = &d->calib;
    int32_t v = d->t_fine - 76800;
    v = (((adc_H << 14) - ((int32_t)c->dig_H4 << 20) -
          ((int32_t)c->dig_H5 * v) + 16384) >> 15) *
        (((((((v * (int32_t)c->dig_H6) >> 10) *
             (((v * (int32_t)c->dig_H3) >> 11) + 32768)) >> 10) +
           2097152) * (int32_t)c->dig_H2 + 8192) >> 14);
    v -= ((((v >> 15) * (v >> 15)) >> 7) * (int32_t)c->dig_H1) >> 4;
    if (v < 0) v = 0;
    if (v > 419430400) v = 419430400;
    return (float)(v >> 12) / 1024.0f;
}

/* ── Public API ──────────────────────────────────────────────── */

esp_err_t bme280_init(i2c_master_bus_handle_t bus,
                      uint8_t addr,
                      bme280_handle_t *out_dev)
{
    struct bme280_dev *d = calloc(1, sizeof(*d));
    if (!d) return ESP_ERR_NO_MEM;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = I2C_SPEED,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &d->handle));

    /* Verify chip ID */
    uint8_t chip_id;
    ESP_ERROR_CHECK(reg_read(d, BME280_REG_CHIP_ID, &chip_id, 1));
    if (chip_id != BME280_CHIP_ID) {
        ESP_LOGE(TAG, "Unexpected chip ID 0x%02X (expected 0x60)", chip_id);
        return ESP_ERR_NOT_FOUND;
    }

    /* Soft reset */
    reg_write(d, BME280_REG_RESET, 0xB6);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* Load calibration */
    ESP_ERROR_CHECK(load_calibration(d));

    /* Configure: osrs_h=1, osrs_t=2, osrs_p=2, normal mode */
    reg_write(d, BME280_REG_CTRL_HUM,  0x01);          /* hum osrs x1 */
    reg_write(d, BME280_REG_CONFIG,    0x00);           /* no IIR filter */
    reg_write(d, BME280_REG_CTRL_MEAS, (2<<5)|(2<<2)|3); /* normal mode */

    *out_dev = d;
    return ESP_OK;
}

esp_err_t bme280_read(bme280_handle_t dev, bme280_data_t *data)
{
    struct bme280_dev *d = (struct bme280_dev *)dev;

    /* In normal mode the sensor streams continuously; just read data registers */
    uint8_t buf[8];
    esp_err_t ret = reg_read(d, BME280_REG_DATA_START, buf, 8);
    if (ret != ESP_OK) return ret;

    int32_t adc_P = ((int32_t)buf[0] << 12) | ((int32_t)buf[1] << 4)
                    | (buf[2] >> 4);
    int32_t adc_T = ((int32_t)buf[3] << 12) | ((int32_t)buf[4] << 4)
                    | (buf[5] >> 4);
    int32_t adc_H = ((int32_t)buf[6] << 8)  |  buf[7];

    data->temperature = compensate_temperature(d, adc_T);
    data->pressure    = compensate_pressure(d, adc_P);
    data->humidity    = compensate_humidity(d, adc_H);
    return ESP_OK;
}
