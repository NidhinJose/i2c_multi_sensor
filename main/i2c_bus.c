#include "i2c_bus.h"
#include "esp_log.h"

static const char *TAG = "I2C_BUS";

esp_err_t i2c_bus_init(i2c_master_bus_handle_t *out_handle)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port      = I2C_PORT,
        .sda_io_num    = I2C_SDA_PIN,
        .scl_io_num    = I2C_SCL_PIN,
        .clk_source    = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t ret = i2c_new_master_bus(&bus_cfg, out_handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "I2C bus initialised (SDA=%d SCL=%d %d Hz)",
                 I2C_SDA_PIN, I2C_SCL_PIN, I2C_SPEED);
    }
    return ret;
}
