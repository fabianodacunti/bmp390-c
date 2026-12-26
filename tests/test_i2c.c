/*******************************************************************************
 * @file   test_i2c.c
 * @brief  Checks of the I2C bus part, against the fake chip.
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
 * @brief Builds the interfaces of the library on top of a fake chip, using I2C.
 * @param[in] chip Fake chip the bus function talks to.
 * @return The interfaces, ready for bmp390_init().
 */
static bmp390_interfaces_t make_interfaces(fake_chip_t *chip)
{
    bmp390_interfaces_t interfaces = {.delay_ms = fake_delay_ms, .context = chip, .i2c_transfer = fake_i2c_transfer};

    return interfaces;
}

/** @brief Exactly one bus member must be provided. */
static void test_one_bus(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_interfaces_t no_bus = {.delay_ms = fake_delay_ms, .context = &chip};

    fake_chip_init(&chip);
    CHECK(bmp390_init(&dev, &no_bus) == BMP390_ERR_ARG);
}

/** @brief The init tells an absent chip from a wrong chip and from a bus failure. */
static void test_init_errors(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = make_interfaces(&chip);

    /* Nobody answers (NACK): not found. */
    chip.nack = true;
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_NOT_FOUND);
    CHECK(!dev.initialized);
    chip.nack = false;

    /* Something answers, but with another identification: not found. */
    chip.regs[FAKE_REG_ID] = 0x00U;
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_NOT_FOUND);
    chip.regs[FAKE_REG_ID] = FAKE_CHIP_ID;

    /* The bus fails in another way: bus error. */
    chip.fail_code = BMP390_BUS_ERR_TIMEOUT;
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_BUS);
    chip.fail_code = BMP390_BUS_OK;

    /* Repeating the init after the failures recovers the instance. */
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(dev.chip_id == FAKE_CHIP_ID);
}

/**
 * @brief The framing: the start command is written, and reads work only if the register address goes in the same call
 * as the read (the fake refuses a read without it).
 */
static void test_framing(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = make_interfaces(&chip);

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
    CHECK(chip.regs[FAKE_REG_CONTROL] == FAKE_CMD_START);
    CHECK(fabsf(data.pressure_pa - FAKE_EXPECTED_PRESSURE_PA) < FAKE_TOLERANCE_PA);
}

/** @brief A bus failure during the read gives a bus error and leaves the output intact (all or nothing). */
static void test_bus_failure(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {.temperature_c = 1.0f, .pressure_pa = 2.0f};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = make_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    /* A read makes four transactions (old data, start, status, data). Fail the fourth, which is the data. */
    chip.fail_after = chip.transactions + 3U;
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_BUS);
    CHECK(data.temperature_c == 1.0f);
    CHECK(data.pressure_pa == 2.0f);
    CHECK(!bmp390_has_valid_data(&dev));
    CHECK(isnan(bmp390_get_pressure_pa(&dev)));

    /* The next read, with the bus back, works: nothing is sticky. */
    chip.fail_after = 0U;
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
    CHECK(fabsf(data.temperature_c - FAKE_EXPECTED_TEMPERATURE_C) < FAKE_TOLERANCE_C);
}

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

int main(void)
{
    test_one_bus();
    test_init_errors();
    test_framing();
    test_bus_failure();
    return check_report("test_i2c");
}
