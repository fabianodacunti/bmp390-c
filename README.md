# bmp390

Pressure and temperature driver for the Bosch BMP390, on I2C or SPI.

Portable C99 driver for the Bosch Sensortec BMP390 (barometric pressure, in pascals, and temperature, in degrees
Celsius). The core has no platform headers: everything it needs from the platform comes through the interfaces that the caller fills in.

## Platforms

- **Any platform:** the core in `src/` and `include/` is plain C99. To use it, implement the interfaces described in
  the contract of `include/bmp390.h` (the bus transfer function and `delay_ms`) and pass them to `bmp390_init`.
- **ESP-IDF only:** this repository is also an ESP-IDF component (`CMakeLists.txt` and `idf_component.yml`), and
  `examples/esp_idf` is an ESP-IDF project that uses it. The interfaces for ESP-IDF come from a separate adapter
  component, which the example takes as a dependency. None of this is needed on other platforms.

## Chip and datasheet

Bosch Sensortec, BMP390 Datasheet, BST-BMP390-DS002-07, revision 1.7 (March 2021), checked on 2026-11-27.

Each call to `bmp390_read()` starts one conversion in forced mode, waits for it and returns both values, compensated
with the factory calibration that the library reads at init. The oversampling of each quantity is chosen with
`bmp390_configure()` (the default is pressure x8 and temperature x1). The normal mode, the output filter, the FIFO and
the interrupt pin are not used.

## Buses

- I2C: addresses 0x76 (SDO to ground) and 0x77 (SDO to the supply of the interface). Up to 400 kHz in fast mode; the
  3.4 MHz of `BMP390_I2C_MAX_HZ` needs high speed mode on the host, which many microcontrollers (the ESP32-S3 among
  them) do not have. Not validated on hardware yet.
- SPI: mode 0 (the chip also accepts mode 3), up to 10 MHz, 4-wire. Not validated on hardware yet.

## What your application must provide

Pins, pull-up resistors, power and interrupt lines belong to your application, not to the library. For this chip, from
the datasheet (section 5): the SDO pin must not float, because it sets the I2C address; for I2C, CSB goes to the supply
of the interface (a CSB that was low once locks the chip in SPI mode until the next power-on) and SDA and SCL need
pull-up resistors; the INT pin is not used by the library.

## Example (ESP-IDF)

The example below uses the ESP-IDF adapter; on another platform, only the lines that fill the interfaces change.

```c
#include <stdio.h>

#include "adapter.h"
#include "bmp390.h"

void app_main(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = GPIO_NUM_8,
        .scl_io_num = GPIO_NUM_9,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t i2c_bus = NULL;
    adapter_i2c_t bus = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};

    if (i2c_new_master_bus(&bus_config, &i2c_bus) != ESP_OK ||
        adapter_i2c_init(&bus, i2c_bus, BMP390_I2C_ADDR_LOW, 400000U, ADAPTER_I2C_TIMEOUT_DEFAULT_MS) != ESP_OK) {
        printf("bus not created\n");
        return;
    }

    bmp390_interfaces_t interfaces = {ADAPTER_I2C_INTERFACES(&bus), .delay_ms = adapter_delay_ms};

    if (bmp390_init(&dev, &interfaces) != BMP390_OK) {
        printf("chip not found\n");
        return;
    }
    if (bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK) {
        printf("%.2f C, %.1f Pa\n", (double)data.temperature_c, (double)data.pressure_pa);
    }
}
```

## Dependencies

C99 only. No dynamic allocation, no global variables.

## Compatibility

The public structures change between versions. Read the notes of each version when updating.

## License and version

MIT (see `LICENSE`). The version is `BMP390_VERSION_STRING`, in `include/bmp390.h`, and is the same as the tag of the
repository and as the one in `idf_component.yml`.
