/*******************************************************************************
 * @file   test_calib.c
 * @brief  Checks of the calib part, against the fake chip.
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
 * @brief The coefficients are the stored integers divided by the powers of two of the datasheet (8.4), with the sign.
 *
 * Each division is by a power of two, so the result is exact in double and the comparison needs no tolerance.
 */
static void test_coefficients(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    /* The raw values in the fake: T1 28000, T2 19000, T3 -10, P1 27028, P2 16000, P3 10, P4 -5, P5 4000, P6 6000,
     * P7 -20, P8 5, P9 1000, P10 -3, P11 7. */
    CHECK(dev.calib.par_t1 == 28000.0 * 256.0);
    CHECK(dev.calib.par_t2 == 19000.0 / 1073741824.0);
    CHECK(dev.calib.par_t3 == -10.0 / 281474976710656.0);
    CHECK(dev.calib.par_p1 == (27028.0 - 16384.0) / 1048576.0);
    CHECK(dev.calib.par_p2 == (16000.0 - 16384.0) / 536870912.0);
    CHECK(dev.calib.par_p3 == 10.0 / 4294967296.0);
    CHECK(dev.calib.par_p4 == -5.0 / 137438953472.0);
    CHECK(dev.calib.par_p5 == 4000.0 * 8.0);
    CHECK(dev.calib.par_p6 == 6000.0 / 64.0);
    CHECK(dev.calib.par_p7 == -20.0 / 256.0);
    CHECK(dev.calib.par_p8 == 5.0 / 32768.0);
    CHECK(dev.calib.par_p9 == 1000.0 / 281474976710656.0);
    CHECK(dev.calib.par_p10 == -3.0 / 281474976710656.0);
    CHECK(dev.calib.par_p11 == 7.0 / 36893488147419103232.0);
}

/** @brief The calibration is read at init, used by the read, and read again by a repeated init. */
static void test_calib_is_used(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
    CHECK(fabsf(data.pressure_pa - FAKE_EXPECTED_PRESSURE_PA) < FAKE_TOLERANCE_PA);

    /* The chip now says P1 = 28028 (raw bytes 0x7C, 0x6D); the instance does not know until the init runs again. */
    chip.regs[FAKE_REG_CALIB + 5U] = 0x7CU;
    chip.regs[FAKE_REG_CALIB + 6U] = 0x6DU;
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
    CHECK(fabsf(data.pressure_pa - FAKE_EXPECTED_PRESSURE_PA) < FAKE_TOLERANCE_PA);

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
    CHECK(dev.calib.par_p1 == (28028.0 - 16384.0) / 1048576.0);
    CHECK(bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK);
    CHECK(fabsf(data.pressure_pa - 106191.371f) < FAKE_TOLERANCE_PA); /* Computed apart, with P1 = 28028. */
    CHECK(fabsf(data.temperature_c - FAKE_EXPECTED_TEMPERATURE_C) < FAKE_TOLERANCE_C); /* Not affected by P1. */
}

/** @brief A failure while reading the calibration leaves the instance not initialized. */
static void test_calib_failure(void)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);

    /* Before the calibration the init makes four transactions: the identification, the event read that clears the flag,
     * the reset command and one check of the reset. The calibration read is the fifth; fail it. */
    chip.fail_after = 4U;
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_ERR_BUS);
    CHECK(!dev.initialized);
    chip.fail_after = 0U;

    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);
}

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

int main(void)
{
    test_coefficients();
    test_calib_is_used();
    test_calib_failure();
    return check_report("test_calib");
}
