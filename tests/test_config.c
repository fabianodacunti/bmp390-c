/*******************************************************************************
 * @file   test_config.c
 * @brief  Checks of the update_bits and config parts, against the fake chip.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include "bmp390.h"

#include "check.h"
#include "fake_chip.h"

/* *****************************************************************************
 * Private Functions
 ******************************************************************************/

/**
 * @brief The init applies the default configuration, and the bits outside the fields survive every write.
 *
 * The OSR register has osr_p in bits 2..0 and osr_t in bits 5..3 (datasheet 4.3.18); the fake keeps 0xC0 in the other
 * bits, and those bits must still be there after every write.
 */
static void test_default_and_other_bits(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_config_t config = bmp390_config_default();
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(dev.config.oversampling_pressure == BMP390_OVERSAMPLING_X8);
    CHECK(dev.config.oversampling_temperature == BMP390_OVERSAMPLING_X1);
    CHECK(chip.regs[FAKE_REG_CONFIG] == (FAKE_CONFIG_OTHER_BITS | 3U)); /* osr_p = 3 (x8), osr_t = 0 (x1). */

    /* Pressure x32 (5) and temperature x4 (2). */
    config.oversampling_pressure = BMP390_OVERSAMPLING_X32;
    config.oversampling_temperature = BMP390_OVERSAMPLING_X4;
    CHECK(bmp390_configure(&dev, &config) == BMP390_OK);
    CHECK(chip.regs[FAKE_REG_CONFIG] == (FAKE_CONFIG_OTHER_BITS | (2U << 3) | 5U));

    /* Another choice: the bits that belong to no field are still there. */
    config.oversampling_pressure = BMP390_OVERSAMPLING_X2;
    config.oversampling_temperature = BMP390_OVERSAMPLING_X1;
    CHECK(bmp390_configure(&dev, &config) == BMP390_OK);
    CHECK(chip.regs[FAKE_REG_CONFIG] == (FAKE_CONFIG_OTHER_BITS | 1U));
}

/** @brief Every value of the oversampling is written to its field, and the fields do not mix. */
static void test_every_value(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_config_t config = bmp390_config_default();
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    for (uint32_t value = 0U; value <= (uint32_t)BMP390_OVERSAMPLING_X32; ++value) {
        config.oversampling_pressure = (bmp390_oversampling_t)value;
        config.oversampling_temperature = (bmp390_oversampling_t)(BMP390_OVERSAMPLING_X32 - value);
        CHECK(bmp390_configure(&dev, &config) == BMP390_OK);
        CHECK(chip.regs[FAKE_REG_CONFIG] ==
              (FAKE_CONFIG_OTHER_BITS | ((uint32_t)(BMP390_OVERSAMPLING_X32 - value) << 3) | value));
    }
}

/** @brief The configuration is validated before anything is written, and not before the init. */
static void test_validation(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_config_t config = bmp390_config_default();
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    CHECK(bmp390_configure(&dev, &config) == BMP390_ERR_NOT_INIT);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(bmp390_configure(NULL, &config) == BMP390_ERR_ARG);
    CHECK(bmp390_configure(&dev, NULL) == BMP390_ERR_ARG);

    uint32_t transactions = chip.transactions;

    config.oversampling_pressure = (bmp390_oversampling_t)99;
    CHECK(bmp390_configure(&dev, &config) == BMP390_ERR_ARG);
    config = bmp390_config_default();
    config.oversampling_temperature = (bmp390_oversampling_t)6; /* One above x32. */
    CHECK(bmp390_configure(&dev, &config) == BMP390_ERR_ARG);

    /* Nothing reached the chip, and the instance kept its configuration. */
    CHECK(chip.transactions == transactions);
    CHECK(dev.initialized);
    CHECK(dev.config.oversampling_pressure == BMP390_OVERSAMPLING_X8);
}

/** @brief A failure in the middle of the configure keeps the old configuration, and the init recovers. */
static void test_failures(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_config_t config = bmp390_config_default();
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    config.oversampling_pressure = BMP390_OVERSAMPLING_X4;
    config.oversampling_temperature = BMP390_OVERSAMPLING_X2;

    /* The update reads and then writes: fail the write, which is the second transaction. */
    chip.fail_after = chip.transactions + 1U;
    CHECK(bmp390_configure(&dev, &config) == BMP390_ERR_BUS);
    CHECK(dev.config.oversampling_pressure == BMP390_OVERSAMPLING_X8);
    CHECK(dev.config.oversampling_temperature == BMP390_OVERSAMPLING_X1);
    chip.fail_after = 0U;

    /* A chip that stops answering is "not found". */
    chip.nack = true;
    CHECK(bmp390_configure(&dev, &config) == BMP390_ERR_NOT_FOUND);
    chip.nack = false;

    /* A chip that ignores the writes is caught by the read back. */
    chip.ignore_config_writes = true;
    CHECK(bmp390_configure(&dev, &config) == BMP390_ERR_BUS);
    CHECK(dev.config.oversampling_pressure == BMP390_OVERSAMPLING_X8);
    chip.ignore_config_writes = false;

    /* The recovery: init applies the default configuration, and the caller chooses again. */
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(dev.config.oversampling_pressure == BMP390_OVERSAMPLING_X8);
    CHECK(bmp390_configure(&dev, &config) == BMP390_OK);
    CHECK(dev.config.oversampling_pressure == BMP390_OVERSAMPLING_X4);
    CHECK(dev.config.oversampling_temperature == BMP390_OVERSAMPLING_X2);
}

/** @brief The information shows the configuration in use. */
static void test_info(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_info_t info = {0};
    bmp390_config_t config = bmp390_config_default();
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    CHECK(bmp390_get_info(&dev, &info) == BMP390_OK);
    CHECK(info.config.oversampling_pressure == BMP390_OVERSAMPLING_X1); /* Zero before the init. */

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    config.oversampling_pressure = BMP390_OVERSAMPLING_X16;
    config.oversampling_temperature = BMP390_OVERSAMPLING_X2;
    CHECK(bmp390_configure(&dev, &config) == BMP390_OK);
    CHECK(bmp390_get_info(&dev, &info) == BMP390_OK);
    CHECK(info.config.oversampling_pressure == BMP390_OVERSAMPLING_X16);
    CHECK(info.config.oversampling_temperature == BMP390_OVERSAMPLING_X2);
}

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

int main(void)
{
    test_default_and_other_bits();
    test_every_value();
    test_validation();
    test_failures();
    test_info();
    return check_report("test_config");
}
