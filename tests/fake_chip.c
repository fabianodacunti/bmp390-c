/*******************************************************************************
 * @file   fake_chip.c
 * @brief  Implementation of the fake chip and the fake delay.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include "fake_chip.h"

#include <string.h>

/* *****************************************************************************
 * Private Macros
 ******************************************************************************/

/** @brief Largest read the fake accepts in one transaction, in bytes. */
#define FAKE_READ_MAX (32U)

/** @brief Bit 7 of the SPI control byte: set to read, clear to write. */
#define FAKE_SPI_READ_BIT (0x80U)
/** @brief Byte the fake sends in place of the dummy byte, so a library that does not skip it is caught. */
#define FAKE_SPI_DUMMY (0xA5U)

/* *****************************************************************************
 * Private Variables
 ******************************************************************************/

/** @brief Number of calls to fake_delay_ms() since the last reset. */
static uint32_t delay_calls = 0U;

/* *****************************************************************************
 * Private Functions
 ******************************************************************************/

/**
 * @brief Register file of the chip: the part the buses share.
 * @param[in,out] chip        Fake chip.
 * @param[in]     reg         Address of the first register.
 * @param[in]     data        Bytes to write from reg on, or NULL.
 * @param[in]     data_length Number of bytes to write; zero for a read.
 * @param[out]    rx          Buffer for the bytes to read, or NULL.
 * @param[in]     rx_length   Number of bytes to read; zero for a write.
 * @return BMP390_BUS_OK, or the error the test asked for.
 */
static int chip_access(fake_chip_t *chip, uint8_t reg, const uint8_t *data, size_t data_length, uint8_t *rx,
                       size_t rx_length)
{
    ++chip->transactions;

    if (chip->nack) {
        return BMP390_BUS_ERR_NACK;
    }
    if (chip->fail_code != BMP390_BUS_OK) {
        return chip->fail_code;
    }
    if (chip->fail_after != 0U && chip->transactions > chip->fail_after) {
        return BMP390_BUS_ERR_OTHER;
    }

    if (rx_length == 0U) {
        /* Write: the bytes go to consecutive registers. */
        for (size_t i = 0U; i < data_length; ++i) {
            uint8_t address = (uint8_t)(reg + i);

            if (chip->ignore_config_writes && address == FAKE_REG_CONFIG) {
                continue;
            }

            chip->regs[address] = data[i];
        }
        if (reg == FAKE_REG_CONTROL && data_length > 0U && data[0] == FAKE_CMD_START) {
            chip->pending_polls = chip->polls_before_ready;
        }
        if (reg == FAKE_REG_CMD && data_length > 0U && data[0] == FAKE_CMD_SOFT_RESET) {
            /* A reset puts the user settings back to their defaults and, when it is complete, sets por_detected. */
            ++chip->resets;
            chip->regs[FAKE_REG_CONTROL] = 0U;
            chip->regs[FAKE_REG_CONFIG] = FAKE_CONFIG_OTHER_BITS;
            if (!chip->reset_never_completes) {
                chip->regs[FAKE_REG_EVENT] |= FAKE_EVENT_POR;
            }
        }
        return BMP390_BUS_OK;
    }

    for (size_t i = 0U; i < rx_length; ++i) {
        uint8_t address = (uint8_t)(reg + i);

        if (address == FAKE_REG_STATUS) {
            if (chip->pending_polls > 0U) {
                --chip->pending_polls; /* The flags stay as they are: only a read of the data clears them. */
            } else {
                chip->regs[address] = (uint8_t)(chip->regs[address] | FAKE_STATUS_READY);
            }
            if (chip->temperature_never_ready) {
                chip->regs[address] = (uint8_t)(chip->regs[address] & ~FAKE_STATUS_TEMPERATURE);
            }
        }
        rx[i] = chip->regs[address];
        if (address >= FAKE_REG_DATA && address < FAKE_REG_DATA + 3U) {
            chip->regs[FAKE_REG_STATUS] = (uint8_t)(chip->regs[FAKE_REG_STATUS] & ~FAKE_STATUS_PRESSURE);
        }
        if (address >= FAKE_REG_DATA + 3U && address < FAKE_REG_DATA + 6U) {
            chip->regs[FAKE_REG_STATUS] = (uint8_t)(chip->regs[FAKE_REG_STATUS] & ~FAKE_STATUS_TEMPERATURE);
        }
        if (address == FAKE_REG_EVENT) {
            chip->regs[address] = (uint8_t)(chip->regs[address] & ~FAKE_EVENT_POR); /* Cleared when read. */
        }
    }
    return BMP390_BUS_OK;
}

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

void fake_chip_init(fake_chip_t *chip)
{
    memset(chip, 0, sizeof(*chip));
    chip->fail_code = BMP390_BUS_OK;
    chip->regs[FAKE_REG_ID] = FAKE_CHIP_ID;

    /* The power-on reset has been done: the flag is set until somebody reads it. */
    chip->regs[FAKE_REG_EVENT] = FAKE_EVENT_POR;

    /* Raw pressure 6492129 and raw temperature 8400000, three bytes each, least significant first. */
    static const uint8_t result[6] = {0xE1U, 0x0FU, 0x63U, 0x80U, 0x2CU, 0x80U};

    memcpy(&chip->regs[FAKE_REG_DATA], result, sizeof(result));

    chip->regs[FAKE_REG_CONFIG] = FAKE_CONFIG_OTHER_BITS;

    /* Factory calibration (table 24): T1 28000, T2 19000, T3 -10, P1 27028, P2 16000, P3 10, P4 -5, P5 4000, P6 6000,
     * P7 -20, P8 5, P9 1000, P10 -3, P11 7; the 16-bit values are least significant byte first. */
    static const uint8_t calib[FAKE_CALIB_LENGTH] = {0x60U, 0x6DU, 0x38U, 0x4AU, 0xF6U, 0x94U, 0x69U,
                                                     0x80U, 0x3EU, 0x0AU, 0xFBU, 0xA0U, 0x0FU, 0x70U,
                                                     0x17U, 0xECU, 0x05U, 0xE8U, 0x03U, 0xFDU, 0x07U};

    memcpy(&chip->regs[FAKE_REG_CALIB], calib, sizeof(calib));
}

bmp390_interfaces_t fake_chip_base_interfaces(fake_chip_t *chip)
{
    bmp390_interfaces_t interfaces = {.delay_ms = fake_delay_ms, .context = chip};

    /* The base tests use I2C when the library has it, and SPI otherwise. */
    interfaces.i2c_transfer = fake_i2c_transfer;
    interfaces.spi_transfer = NULL; /* I2C wins when the library has both buses. */
    return interfaces;
}

int fake_i2c_transfer(void *context, const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_length)
{
    fake_chip_t *chip = (fake_chip_t *)context;

    if (tx_length == 0U || rx_length > FAKE_READ_MAX) {
        return BMP390_BUS_ERR_ARG; /* The library always sends the register address first. */
    }

    /* A read is the address and the read in one call, which is the repeated start: a call without the address is
     * refused above, so a library that splits it in two would fail its tests. */
    return chip_access(chip, tx[0], &tx[1], tx_length - 1U, rx, rx_length);
}

int fake_spi_transfer(void *context, const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_length)
{
    fake_chip_t *chip = (fake_chip_t *)context;
    uint8_t body[FAKE_READ_MAX] = {0};
    bool is_read = (tx_length > 0U) && ((tx[0] & FAKE_SPI_READ_BIT) != 0U);

    if (tx_length == 0U) {
        return BMP390_BUS_ERR_ARG;
    }

    if (rx_length == 0U) {
        /* Write: the control byte has bit 7 clear. */
        if (is_read) {
            return BMP390_BUS_ERR_ARG;
        }
        return chip_access(chip, tx[0], &tx[1], tx_length - 1U, NULL, 0U);
    }

    /* Read: a control byte with bit 7 set, then one dummy byte, then the data. */
    if (!is_read || tx_length != 1U || rx_length < 2U || (rx_length - 1U) > FAKE_READ_MAX) {
        return BMP390_BUS_ERR_ARG;
    }

    int code = chip_access(chip, (uint8_t)(tx[0] & ~FAKE_SPI_READ_BIT), NULL, 0U, body, rx_length - 1U);

    if (code == BMP390_BUS_OK) {
        rx[0] = FAKE_SPI_DUMMY;
        memcpy(&rx[1], body, rx_length - 1U);
    }
    return code;
}

void fake_delay_ms(uint32_t ms)
{
    (void)ms;
    ++delay_calls;
}

void fake_delay_reset(void)
{
    delay_calls = 0U;
}

uint32_t fake_delay_count(void)
{
    return delay_calls;
}
