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

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

int main(void)
{
    test_one_bus();
    test_init_errors();
    return check_report("test_i2c");
}
