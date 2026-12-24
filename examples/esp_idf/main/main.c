/*******************************************************************************
 * @file   main.c
 * @brief  Example: reads the temperature and the pressure once, with the library and the ESP-IDF adapter.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include <stdio.h>

#include "adapter.h"
#include "bmp390.h"

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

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
