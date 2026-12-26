/*******************************************************************************
 * @file   test_base.c
 * @brief  Checks of the library base: arguments, life cycle, timeout, errors and results.
 *
 * It runs against the fake chip, so it needs no hardware.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include "bmp390.h"

#include <math.h>
#include <string.h>

#include "check.h"
#include "fake_chip.h"

/* *****************************************************************************
 * Private Functions
 ******************************************************************************/

/** @brief Arguments of bmp390_init() and bmp390_deinit(). */
static void test_arguments(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_interfaces_t interfaces = {0};
    bmp390_interfaces_t without_delay = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    without_delay = interfaces;
    without_delay.delay_ms = NULL;

    CHECK(bmp390_init(NULL, &interfaces) == BMP390_ERR_ARG);
    CHECK(bmp390_init(&dev, NULL) == BMP390_ERR_ARG);
    CHECK(bmp390_init(&dev, &without_delay) == BMP390_ERR_ARG);
    CHECK(bmp390_deinit(NULL) == BMP390_ERR_ARG);
}

/** @brief A zeroed instance is not initialized and has no data. */
static void test_not_initialized(void)
{
    bmp390_t dev = {0};
    bmp390_data_t data = {0};

    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_NOT_INIT);
    CHECK(!bmp390_has_valid_data(&dev));
    CHECK(!bmp390_has_valid_data(NULL));
    CHECK(isnan(bmp390_get_temperature_c(&dev)));
    CHECK(isnan(bmp390_get_pressure_pa(&dev)));
    CHECK(isnan(bmp390_get_temperature_c(NULL)));
    CHECK(isnan(bmp390_get_pressure_pa(NULL)));
}

/** @brief Life cycle: init, repeated init (also with the stored interfaces), read arguments and deinit. */
static void test_life_cycle(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(dev.initialized);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    /* The natural recovery call: the interfaces are the ones the instance already holds. */
    CHECK(bmp390_init(&dev, &dev.interfaces) == BMP390_OK);
    CHECK(dev.initialized);

    CHECK(bmp390_read(&dev, NULL, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_ARG);
    CHECK(bmp390_read(NULL, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_ARG);
    CHECK(bmp390_deinit(&dev) == BMP390_OK);
    CHECK(!dev.initialized);
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_NOT_INIT);
}

/** @brief The timeout is counted in checks, and the default is used when asked. */
static void test_timeout(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {.temperature_c = 1.0f, .pressure_pa = 2.0f};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    /* A chip that never gets ready: the wait ends by the timeout. */
    chip.polls_before_ready = 1000U;

    fake_delay_reset();
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_TIMEOUT);
    CHECK(fake_delay_count() == BMP390_TIMEOUT_DEFAULT_MS);

    fake_delay_reset();
    CHECK(bmp390_read(&dev, &data, 5U) == BMP390_ERR_TIMEOUT);
    CHECK(fake_delay_count() == 5U);

    /* A failed read leaves the output untouched and invalidates the stored result. */
    CHECK(data.temperature_c == 1.0f);
    CHECK(data.pressure_pa == 2.0f);
    CHECK(!bmp390_has_valid_data(&dev));
    CHECK(isnan(bmp390_get_temperature_c(&dev)));
    CHECK(isnan(bmp390_get_pressure_pa(&dev)));

    /* A failed read is not sticky: the next one, with the chip ready, works. */
    chip.polls_before_ready = 0U;
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
    CHECK(bmp390_has_valid_data(&dev));
}

/** @brief A result left from a measurement that ended after the timeout is not taken for the next one. */
static void test_old_result_discarded(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    /* The flags of an old measurement are still up, and the new one never ends. */
    chip.regs[FAKE_REG_STATUS] |= FAKE_STATUS_READY;
    chip.polls_before_ready = 1000U;
    CHECK(bmp390_read(&dev, &data, 5U) == BMP390_ERR_TIMEOUT);

    /* The old result cannot be read: bus error, and no measurement is started. */
    chip.regs[FAKE_REG_CONTROL] = 0U;
    chip.fail_after = chip.transactions;
    CHECK(bmp390_read(&dev, &data, 5U) == BMP390_ERR_BUS);
    CHECK(chip.regs[FAKE_REG_CONTROL] == 0U);
}

/** @brief The result is read only when both flags of the status are up: the pressure alone is not enough. */
static void test_both_flags(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    chip.temperature_never_ready = true;
    CHECK(bmp390_read(&dev, &data, 10U) == BMP390_ERR_TIMEOUT);
    CHECK(!bmp390_has_valid_data(&dev));

    chip.temperature_never_ready = false;
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
}

/** @brief A good read delivers, stores and exposes the result. */
static void test_read(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    chip.polls_before_ready = 3U;

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    fake_delay_reset();
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
    CHECK(fake_delay_count() == 4U); /* Three checks "not ready" and one "ready". */
    CHECK(fabsf(data.temperature_c - FAKE_EXPECTED_TEMPERATURE_C) < FAKE_TOLERANCE_C);
    CHECK(fabsf(data.pressure_pa - FAKE_EXPECTED_PRESSURE_PA) < FAKE_TOLERANCE_PA);
    CHECK(bmp390_has_valid_data(&dev));
    CHECK(bmp390_get_temperature_c(&dev) == data.temperature_c);
    CHECK(bmp390_get_pressure_pa(&dev) == data.pressure_pa);
}

/** @brief Bus problems after the init: a NACK is "not found", anything else is a bus error. */
static void test_bus_errors(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {.temperature_c = 1.0f, .pressure_pa = 2.0f};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    chip.nack = true;
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_NOT_FOUND);
    chip.nack = false;

    chip.fail_code = BMP390_BUS_ERR_TIMEOUT;
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_ERR_BUS);
    chip.fail_code = BMP390_BUS_OK;

    CHECK(data.temperature_c == 1.0f);
    CHECK(data.pressure_pa == 2.0f);
    CHECK(!bmp390_has_valid_data(&dev));
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
}

/** @brief The information works before the init, after a failed init and after a good one. */
static void test_info(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_info_t info = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    CHECK(bmp390_get_info(NULL, &info) == BMP390_ERR_ARG);
    CHECK(bmp390_get_info(&dev, NULL) == BMP390_ERR_ARG);

    /* Before the init: the fixed part is there and the part of the instance is empty. */
    CHECK(bmp390_get_info(&dev, &info) == BMP390_OK);
    CHECK(strcmp(info.library_version, BMP390_VERSION_STRING) == 0);
    CHECK(!info.initialized);

    /* After a failed init: still empty. */
    chip.regs[FAKE_REG_ID] = 0x00U;
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_NOT_FOUND);
    CHECK(bmp390_get_info(&dev, &info) == BMP390_OK);
    CHECK(!info.initialized);
    CHECK(info.chip_id == 0U);
    chip.regs[FAKE_REG_ID] = FAKE_CHIP_ID;

    /* After the init, with the identification read from the chip. */
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(bmp390_get_info(&dev, &info) == BMP390_OK);
    CHECK(info.initialized);
    CHECK(info.chip_id == FAKE_CHIP_ID);
    CHECK(strcmp(info.chip_name, "BMP390") == 0);
}

/** @brief The init resets the chip and waits for the flag; a reset that never finishes is a timeout. */
static void test_reset(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    /* The chip starts with the flag set by the power-on: the init must not take it for the end of its own reset. */
    fake_delay_reset();
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(chip.resets == 1U);
    CHECK(fake_delay_count() == 1U); /* The flag was there at the first check. */

    /* A chip that never sets the flag: ten checks of the reset, then a timeout, and the instance is not ready. */
    chip.reset_never_completes = true;
    fake_delay_reset();
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_TIMEOUT);
    CHECK(!dev.initialized);
    CHECK(fake_delay_count() == 10U);
    CHECK(chip.resets == 2U);
    chip.reset_never_completes = false;

    /* The recovery: the next init works. */
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
}

/** @brief The deinit puts the chip to sleep with both sensors off. */
static void test_deinit_sleeps(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
    CHECK(chip.regs[FAKE_REG_CONTROL] == FAKE_CMD_START);

    CHECK(bmp390_deinit(&dev) == BMP390_OK);
    CHECK(chip.regs[FAKE_REG_CONTROL] == 0U);
}

/** @brief Every status has a name, and the version text can be joined to other strings. */
static void test_names(void)
{
    const char banner[] = "bmp390 " BMP390_VERSION_STRING;

    CHECK(bmp390_status_name(BMP390_OK) != NULL);
    CHECK(bmp390_status_name(BMP390_ERR_CRC) != NULL);
    CHECK(bmp390_status_name((bmp390_status_t)99) != NULL);
    CHECK(strlen(banner) > strlen("bmp390 "));
}

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

int main(void)
{
    test_arguments();
    test_not_initialized();
    test_life_cycle();
    test_timeout();
    test_old_result_discarded();
    test_read();
    test_both_flags();
    test_bus_errors();
    test_info();
    test_reset();
    test_deinit_sleeps();
    test_names();
    return check_report("test_base");
}
