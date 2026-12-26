/*******************************************************************************
 * @file   test_spi.c
 * @brief  Checks of the SPI bus part, against the fake chip.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include "bmp390.h"

#include <math.h>

#include "check.h"
#include "fake_chip.h"

/* *****************************************************************************
 * Private Functions
 ******************************************************************************/

/**
 * @brief Builds the interfaces of the library on top of a fake chip, using SPI.
 * @param[in] chip Fake chip the bus function talks to.
 * @return The interfaces, ready for bmp390_init().
 */
static bmp390_interfaces_t make_interfaces(fake_chip_t *chip)
{
    bmp390_interfaces_t interfaces = {.delay_ms = fake_delay_ms, .context = chip, .spi_transfer = fake_spi_transfer};

    return interfaces;
}

/** @brief Exactly one bus member must be provided: two are as wrong as none. */
static void test_two_buses(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_interfaces_t both = {0};

    fake_chip_init(&chip);
    both = make_interfaces(&chip);
    both.i2c_transfer = fake_i2c_transfer;

    CHECK(bmp390_init(&dev, &both) == BMP390_ERR_ARG);
}

/** @brief The init works over SPI and reads the identification skipping the dummy byte. */
static void test_init(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = make_interfaces(&chip);

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(dev.chip_id == FAKE_CHIP_ID);

    /* Wrong identification and absent chip are told apart from a bus failure, as over I2C. */
    chip.regs[FAKE_REG_ID] = 0x00U;
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_NOT_FOUND);
    chip.regs[FAKE_REG_ID] = FAKE_CHIP_ID;

    chip.nack = true;
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_NOT_FOUND);
    chip.nack = false;

    chip.fail_code = BMP390_BUS_ERR_TIMEOUT;
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_BUS);
    chip.fail_code = BMP390_BUS_OK;

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
}

/** @brief A read over SPI: the control byte has the right bits, and the result is the same as over I2C. */
static void test_read(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = make_interfaces(&chip);
    chip.polls_before_ready = 2U;

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);

    /* The fake rejects frames with the wrong read bit or without the dummy byte, so a result proves the framing. */
    CHECK(chip.regs[FAKE_REG_CONTROL] == FAKE_CMD_START);
    CHECK(fabsf(data.temperature_c - FAKE_EXPECTED_TEMPERATURE_C) < FAKE_TOLERANCE_C);
    CHECK(fabsf(data.pressure_pa - FAKE_EXPECTED_PRESSURE_PA) < FAKE_TOLERANCE_PA);
    CHECK(bmp390_get_temperature_c(&dev) == data.temperature_c);
}

/** @brief A bus failure over SPI gives a bus error and leaves the output intact. */
static void test_bus_failure(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {.temperature_c = 1.0f, .pressure_pa = 2.0f};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = make_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    chip.fail_after = chip.transactions + 3U; /* Old data, start, status, data: fail the data. */
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_BUS);
    CHECK(data.temperature_c == 1.0f);
    CHECK(data.pressure_pa == 2.0f);
    CHECK(!bmp390_has_valid_data(&dev));
    CHECK(isnan(bmp390_get_pressure_pa(&dev)));
}

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

int main(void)
{
    test_two_buses();
    test_init();
    test_read();
    test_bus_failure();
    return check_report("test_spi");
}
