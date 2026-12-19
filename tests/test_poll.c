/*******************************************************************************
 * @file   test_poll.c
 * @brief  Check that the timeout is rounded up to a whole number of checks.
 *
 * It must be compiled with a poll interval above 1 ms, for example -DBMP390_POLL_MS=5U, because with 1 ms every
 * timeout is already a whole number of checks.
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
 * Private Macros
 ******************************************************************************/

#ifndef BMP390_POLL_MS
#error "test_poll.c needs a poll interval above 1 ms: compile with -DBMP390_POLL_MS=5U"
#endif

/* *****************************************************************************
 * Private Functions
 ******************************************************************************/

/**
 * @brief Counts the checks a read makes when the chip never gets ready.
 * @param[in] timeout_ms Timeout given to bmp390_read().
 * @return Number of calls to the delay function.
 */
static uint32_t checks_for(uint32_t timeout_ms)
{
    fake_chip_t chip = {0};
    bmp390_t dev = {0};
    bmp390_data_t data = {0};
    bmp390_interfaces_t interfaces = {0};

    fake_chip_init(&chip);
    interfaces = fake_chip_base_interfaces(&chip);
    CHECK(bmp390_init(&dev, &interfaces) == BMP390_OK);

    chip.polls_before_ready = 1000000U;
    fake_delay_reset();
    CHECK(bmp390_read(&dev, &data, timeout_ms) == BMP390_ERR_TIMEOUT);
    return fake_delay_count();
}

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

int main(void)
{
    /* The wait is never shorter than asked: a partial interval counts as a whole one. */
    CHECK(checks_for(1U) == 1U);
    CHECK(checks_for(BMP390_POLL_MS) == 1U);
    CHECK(checks_for(BMP390_POLL_MS + 1U) == 2U);
    CHECK(checks_for(7U) == (7U + BMP390_POLL_MS - 1U) / BMP390_POLL_MS);
    CHECK(checks_for(BMP390_TIMEOUT_DEFAULT) == 1U + (BMP390_TIMEOUT_DEFAULT_MS - 1U) / BMP390_POLL_MS);
    return check_report("test_poll");
}
