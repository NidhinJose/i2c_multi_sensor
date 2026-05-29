idf_component_register(
    SRCS
        "main.c"
        "i2c_bus.c"
        "bme280_driver.c"
        "ads1115_driver.c"
    INCLUDE_DIRS "."
    REQUIRES
        nvs_flash
        driver
        esp_timer
)
