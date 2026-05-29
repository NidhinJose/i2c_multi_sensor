# I2C Multi-Sensor

Reads a **BME280** (temperature, pressure, humidity) and **ADS1115**
(4-channel 16-bit ADC) on the same I2C bus using the ESP-IDF v5.x
`i2c_master` driver.  Both sensor drivers are written from scratch
against the manufacturer datasheets — no third-party component manager
dependencies.

## Hardware

```
ESP32 GPIO21 (SDA) ──┬── BME280 SDA
                      └── ADS1115 SDA
ESP32 GPIO22 (SCL) ──┬── BME280 SCL
                      └── ADS1115 SCL
3.3V ────────────── pull-ups (4.7 kΩ) on SDA & SCL
```

| Sensor  | Address | Address pin |
|---------|---------|-------------|
| BME280  | 0x76    | SDO = GND   |
| ADS1115 | 0x48    | ADDR = GND  |

## Architecture

```
app_main → sensor_task
               ├── i2c_bus_init()         — one shared bus handle
               ├── bme280_init()
               ├── ads1115_init()
               └── loop (2 s):
                     bme280_read()        → T / P / H
                     ads1115_read_single() × 4 channels
```

## Files

| File                  | Description                                    |
|-----------------------|------------------------------------------------|
| `main.c`              | Application task, formatted log output         |
| `i2c_bus.c/h`         | Bus init helper (SDA/SCL/speed config)         |
| `bme280_driver.c/h`   | Full Bosch compensation formulas, normal mode  |
| `ads1115_driver.c/h`  | Single-shot conversion, all 4 channels         |

## Build

```bash
idf.py build flash monitor
```

## Expected output

```
I (1234) I2C_MAIN: BME280 → T: 28.45°C  P: 997.62 hPa  H: 62.80%
I (1235) I2C_MAIN: ADS1115 CH4 →   8192 raw  (+1.0240 V)
I (1236) I2C_MAIN: ADS1115 CH5 →      0 raw  (+0.0000 V)
...
```

## Extending

* Add more I2C devices by calling `i2c_master_bus_add_device` with
  different addresses — the mutex-protected bus is shared safely.
* Connect an NTC thermistor to AIN0 and convert raw voltage to
  temperature using the Steinhart-Hart equation.
* Add deep sleep between readings to minimise power consumption.
