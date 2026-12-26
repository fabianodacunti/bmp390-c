/*******************************************************************************
 * @file   fake_chip.h
 * @brief  Fake chip and fake delay for the tests, with no hardware.
 *
 * The fake chip answers the bus functions of the library with a small register
 * file that follows the register map of the BMP390 (datasheet rev. 1.7): the values
 * below must match the macros of the library.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

#ifndef FAKE_CHIP_H
#define FAKE_CHIP_H

#ifdef __cplusplus
extern "C" {
#endif

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bmp390.h"

/* *****************************************************************************
 * Public Macros
 ******************************************************************************/

/** @brief Number of registers of the fake chip. */
#define FAKE_REG_COUNT (256U)
/** @brief Identification register. */
#define FAKE_REG_ID (0x00U)
/** @brief Value of the identification register of the chip. */
#define FAKE_CHIP_ID (0x60U)
/** @brief Event register: the por_detected flag is set after power-on and after a reset, and cleared when read. */
#define FAKE_REG_EVENT (0x10U)
/** @brief Bit of the event register set after power-on or reset. */
#define FAKE_EVENT_POR (0x01U)
/** @brief Status register. */
#define FAKE_REG_STATUS (0x03U)
/** @brief Bits of the status register set when the pressure and the temperature are ready. */
#define FAKE_STATUS_READY (0x60U)
/** @brief Bit of the status register set when the pressure alone is ready. */
#define FAKE_STATUS_PRESSURE (0x20U)
/** @brief Bit of the status register set when the temperature alone is ready. */
#define FAKE_STATUS_TEMPERATURE (0x40U)
/** @brief First register of the result. */
#define FAKE_REG_DATA (0x04U)
/** @brief Register that enables the sensors and sets the mode. */
#define FAKE_REG_CONTROL (0x1BU)
/** @brief Value that starts a measurement: both sensors on, forced mode. */
#define FAKE_CMD_START (0x13U)
/** @brief Register that receives the commands. */
#define FAKE_REG_CMD (0x7EU)
/** @brief Command that resets the chip. */
#define FAKE_CMD_SOFT_RESET (0xB6U)

/** @brief Register with the oversampling of both quantities. */
#define FAKE_REG_CONFIG (0x1CU)
/** @brief Bits of the config register that belong to no field of the library; they must survive a write. */
#define FAKE_CONFIG_OTHER_BITS (0xC0U)

/** @brief First register of the factory calibration. */
#define FAKE_REG_CALIB (0x31U)
/** @brief Number of bytes of the factory calibration. */
#define FAKE_CALIB_LENGTH (21U)

/** @brief Temperature that the fake result gives with the fake calibration, in degrees Celsius. */
#define FAKE_EXPECTED_TEMPERATURE_C (21.746475f)
/** @brief Pressure that the fake result gives with the fake calibration, in pascals. */
#define FAKE_EXPECTED_PRESSURE_PA (99999.9946f)
/** @brief Tolerance of the temperature in the tests, in degrees Celsius: well above the float rounding. */
#define FAKE_TOLERANCE_C (0.001f)
/** @brief Tolerance of the pressure in the tests, in pascals: the float has about 0.008 Pa of resolution at 100 kPa. */
#define FAKE_TOLERANCE_PA (0.05f)

/* *****************************************************************************
 * Public Types
 ******************************************************************************/

/** @brief State of the fake chip; the tests change it to provoke each situation. */
typedef struct {
    uint8_t regs[FAKE_REG_COUNT]; /**< Register file; reads and writes advance the address. */
    uint32_t polls_before_ready;  /**< Status reads answered "not ready" after a start command. */
    uint32_t pending_polls;       /**< Status reads still to be answered "not ready". */
    bool nack;                    /**< Answer a NACK to every transaction. */
    int fail_code;                /**< When not BMP390_BUS_OK, answer this code to every transaction. */
    uint32_t fail_after;          /**< When not zero, fail every transaction after this many have been seen. */
    uint32_t transactions;        /**< Number of transactions seen. */
    bool ignore_config_writes;    /**< Ignore writes to the config register, as a chip that did not keep them. */
    bool reset_never_completes;   /**< A reset command does not set the por_detected flag, as a chip that is stuck. */
    uint32_t resets;              /**< Number of reset commands received. */
    bool temperature_never_ready; /**< The temperature flag of the status never comes up; the pressure flag does. */
} fake_chip_t;

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

/**
 * @brief Puts the fake chip in its power-on state: identified, with its factory calibration and a result ready to read.
 * @param[out] chip Fake chip to initialize.
 */
void fake_chip_init(fake_chip_t *chip);

/**
 * @brief Interfaces of the library on top of a fake chip, for the tests of the base.
 * @param[in] chip Fake chip the bus function talks to.
 * @return The interfaces, ready for bmp390_init().
 */
bmp390_interfaces_t fake_chip_base_interfaces(fake_chip_t *chip);

/**
 * @brief I2C bus function with the contract of bmp390_transfer_fn, backed by a fake chip.
 * @param[in,out] context   Pointer to a fake_chip_t.
 * @param[in]     tx        Bytes to send; the first one is the register address.
 * @param[in]     tx_length Number of bytes to send.
 * @param[out]    rx        Buffer for the bytes to read.
 * @param[in]     rx_length Number of bytes to read.
 * @return BMP390_BUS_OK, or the error the test asked for.
 */
int fake_i2c_transfer(void *context, const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_length);

/**
 * @brief SPI bus function with the contract of bmp390_transfer_fn, backed by a fake chip.
 * @param[in,out] context   Pointer to a fake_chip_t.
 * @param[in]     tx        Bytes to send; the first one is the control byte (bit 7 set to read).
 * @param[in]     tx_length Number of bytes to send.
 * @param[out]    rx        Buffer for the bytes to read; the first one is the dummy byte.
 * @param[in]     rx_length Number of bytes to read, including the dummy byte.
 * @return BMP390_BUS_OK, BMP390_BUS_ERR_ARG for a frame the chip would not understand, or the error the test asked for.
 */
int fake_spi_transfer(void *context, const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_length);

/**
 * @brief Fake delay that only counts its calls.
 * @param[in] ms Time asked for; ignored.
 */
void fake_delay_ms(uint32_t ms);

/** @brief Sets the count of calls to fake_delay_ms() to zero. */
void fake_delay_reset(void);

/**
 * @brief Tells how many times fake_delay_ms() was called since the last reset.
 * @return Number of calls.
 */
uint32_t fake_delay_count(void);

#ifdef __cplusplus
}
#endif

#endif /* FAKE_CHIP_H */
