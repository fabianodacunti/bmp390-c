/*******************************************************************************
 * @file   bmp390.c
 * @brief  Implementation of the bmp390 library.
 *
 * Implementation notes only: written from the datasheet BST-BMP390-DS002-07, revision 1.7 (March 2021). Only forced
 * mode is used: one conversion per read, and the chip goes back to sleep by itself. The filter, the output data rate,
 * the FIFO and the interrupt pin belong to the normal mode and are left alone. The compensation follows the reference
 * implementation of the datasheet (sections 8.4 to 8.6) but in double precision. The datasheet gives no reset time,
 * so the reset waits for the por_detected flag, which the chip sets when the reset is complete.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include "bmp390.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* *****************************************************************************
 * Private Macros
 ******************************************************************************/

#ifndef BMP390_POLL_MS
/**
 * @brief Interval between two checks of "still measuring", in ms.
 *
 * One status read is a short transaction, so 1 ms keeps the wait close to the real conversion time (4.82 ms typical at
 * the lowest oversampling, datasheet table 23).
 */
#define BMP390_POLL_MS (1U)
#endif

/** @brief Name of the library; no parentheses, so it can be joined to other strings. */
#define BMP390_LIBRARY_NAME "bmp390"

/** @brief Name of the chip; no parentheses, so it can be joined to other strings. */
#define BMP390_CHIP_NAME "BMP390"

/** @brief Register that holds the identification of the chip (CHIP_ID, datasheet 4.3.1). */
#define BMP390_REG_ID (0x00U)

/** @brief Value expected in BMP390_REG_ID. */
#define BMP390_CHIP_ID (0x60U)

/** @brief Register with the event flags, cleared when read (EVENT, datasheet 4.3.8). */
#define BMP390_REG_EVENT (0x10U)

/** @brief Bit of BMP390_REG_EVENT set after a power-on or a soft reset (por_detected). */
#define BMP390_EVENT_POR (0x01U)

/** @brief Register with the "result ready" flags (STATUS, datasheet 4.3.4). */
#define BMP390_REG_STATUS (0x03U)

/** @brief Bits of BMP390_REG_STATUS set when the pressure and the temperature are ready (drdy_press, drdy_temp). */
#define BMP390_STATUS_READY (0x60U)

/** @brief First register of the result: pressure in three bytes, then temperature in three (datasheet 4.3.5, 4.3.6). */
#define BMP390_REG_DATA (0x04U)

/** @brief Number of bytes of the result, read in one burst as the datasheet asks (section 3.10). */
#define BMP390_DATA_LENGTH (6U)

/** @brief Register that enables the sensors and sets the mode (PWR_CTRL, datasheet 4.3.17). */
#define BMP390_REG_CONTROL (0x1BU)

/** @brief PWR_CTRL for one measurement: pressure on (bit 0), temperature on (bit 1), forced mode (mode = 01). */
#define BMP390_CMD_START (0x13U)

/** @brief PWR_CTRL that turns both sensors off and sets sleep mode. */
#define BMP390_CMD_SLEEP (0x00U)

/** @brief Register that receives the commands (CMD, datasheet 4.3.23). */
#define BMP390_REG_CMD (0x7EU)

/** @brief Command that resets the chip; every user setting goes back to its default (softreset). */
#define BMP390_CMD_SOFT_RESET (0xB6U)

/** @brief Interval between two checks of the reset, in ms; the power-on time is 2 ms (datasheet, electrical). */
#define BMP390_RESET_POLL_MS (2U)

/** @brief Number of checks of the reset before giving up: 20 ms, ten times the power-on time. */
#define BMP390_RESET_ATTEMPTS (10U)

/** @brief Register that holds the oversampling of both quantities (OSR, datasheet 4.3.18). */
#define BMP390_REG_CONFIG (0x1CU)

/** @brief Bits of BMP390_REG_CONFIG that hold the oversampling of the pressure (osr_p). */
#define BMP390_OSR_P_MASK (0x07U)

/** @brief Position of the oversampling of the pressure in BMP390_REG_CONFIG. */
#define BMP390_OSR_P_SHIFT (0U)

/** @brief Bits of BMP390_REG_CONFIG that hold the oversampling of the temperature (osr_t). */
#define BMP390_OSR_T_MASK (0x38U)

/** @brief Position of the oversampling of the temperature in BMP390_REG_CONFIG. */
#define BMP390_OSR_T_SHIFT (3U)

/** @brief First register of the factory calibration (datasheet table 24). */
#define BMP390_REG_CALIB (0x31U)

/** @brief Number of bytes of the factory calibration, from 0x31 to 0x45. */
#define BMP390_CALIB_LENGTH (21U)

/** @brief Bit 7 of the SPI control byte: set to read, clear to write (datasheet 5.3). */
#define BMP390_SPI_READ_BIT (0x80U)

/** @brief Dummy bytes the chip sends before the data of an SPI read (datasheet 5.3.2). */
#define BMP390_SPI_DUMMY_BYTES (1U)

/** @brief Largest SPI frame the library builds, in bytes: the calibration (21) plus the dummy byte. */
#define BMP390_SPI_FRAME_MAX (22U)

/* *****************************************************************************
 * Private Functions
 ******************************************************************************/

/**
 * @brief Tells whether the platform functions have every required member.
 * @param[in] interfaces Functions to check; not NULL.
 * @return true if the instance can be initialized with them.
 */
static bool interfaces_valid(const bmp390_interfaces_t *interfaces)
{
    uint32_t buses = 0U;

    if (interfaces->i2c_transfer != NULL) {
        ++buses;
    }

    if (interfaces->spi_transfer != NULL) {
        ++buses;
    }

    /* Exactly one bus must be provided, plus the delay. */
    return (interfaces->delay_ms != NULL) && (buses == 1U);
}

/**
 * @brief Translates the code of a bus function into a status.
 * @param[in] code Value returned by the bus function.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND for a NACK (the chip did not answer) or BMP390_ERR_BUS.
 */
static bmp390_status_t bus_status(int code)
{
    if (code == BMP390_BUS_OK) {
        return BMP390_OK;
    }
    if (code == BMP390_BUS_ERR_NACK) {
        return BMP390_ERR_NOT_FOUND;
    }
    return BMP390_ERR_BUS;
}

/**
 * @brief Writes bytes to the chip; the first byte is the register address.
 * @param[in] dev    Instance with the interfaces already copied.
 * @param[in] data   Register address followed by the bytes to write.
 * @param[in] length Number of bytes in data, at least 1.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK), BMP390_ERR_BUS, or BMP390_ERR_ARG for a frame that does not fit.
 * @note The framing of each bus is hidden here, so the rest of the file does not know which bus is in use.
 */
static bmp390_status_t write_regs(const bmp390_t *dev, const uint8_t *data, size_t length)
{
    if (dev->interfaces.i2c_transfer != NULL) {
        return bus_status(dev->interfaces.i2c_transfer(dev->interfaces.context, data, length, NULL, 0U));
    }

    if (dev->interfaces.spi_transfer != NULL) {
        uint8_t frame[BMP390_SPI_FRAME_MAX] = {0};

        if (length > sizeof(frame)) {
            return BMP390_ERR_ARG;
        }
        memcpy(frame, data, length);
        frame[0] &= (uint8_t)~BMP390_SPI_READ_BIT; /* Bit 7 clear: write. */
        return bus_status(dev->interfaces.spi_transfer(dev->interfaces.context, frame, length, NULL, 0U));
    }

    return BMP390_ERR_ARG;
}

/**
 * @brief Reads registers starting at the given address.
 * @param[in]  dev    Instance with the interfaces already copied.
 * @param[in]  reg    Address of the first register.
 * @param[out] data   Receives the bytes read.
 * @param[in]  length Number of bytes to read, at least 1.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK), BMP390_ERR_BUS, or BMP390_ERR_ARG for a read that does not fit.
 */
static bmp390_status_t read_regs(const bmp390_t *dev, uint8_t reg, uint8_t *data, size_t length)
{
    if (dev->interfaces.i2c_transfer != NULL) {
        /* One call writes the register address, repeats the start and reads. */
        return bus_status(dev->interfaces.i2c_transfer(dev->interfaces.context, &reg, 1U, data, length));
    }

    if (dev->interfaces.spi_transfer != NULL) {
        /* A control byte with the read bit set, then the dummy byte(s), then the data. */
        uint8_t control = (uint8_t)(reg | BMP390_SPI_READ_BIT);
        uint8_t rx[BMP390_SPI_FRAME_MAX] = {0};

        if (length > sizeof(rx) - BMP390_SPI_DUMMY_BYTES) {
            return BMP390_ERR_ARG;
        }

        int code =
            dev->interfaces.spi_transfer(dev->interfaces.context, &control, 1U, rx, length + BMP390_SPI_DUMMY_BYTES);

        if (code == BMP390_BUS_OK) {
            memcpy(data, &rx[BMP390_SPI_DUMMY_BYTES], length);
        }
        return bus_status(code);
    }

    return BMP390_ERR_ARG;
}

/**
 * @brief Changes only the bits of a mask in a register, keeping the others.
 * @param[in] dev   Instance with the interfaces already copied.
 * @param[in] reg   Address of the register.
 * @param[in] mask  Bits to change.
 * @param[in] value New value of those bits, already shifted to their position.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK) or BMP390_ERR_BUS.
 * @note The register is always read from the chip, with no cache, and always written back.
 */
static bmp390_status_t update_bits(const bmp390_t *dev, uint8_t reg, uint8_t mask, uint8_t value)
{
    uint8_t current = 0U;
    bmp390_status_t status = read_regs(dev, reg, &current, 1U);

    if (status != BMP390_OK) {
        return status;
    }

    const uint8_t command[2] = {reg, (uint8_t)((current & ~mask) | (value & mask))};

    return write_regs(dev, command, sizeof(command));
}

/**
 * @brief Checks that the chip answers and is the expected one.
 * @param[in,out] dev Instance with the interfaces already copied.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND when the chip does not answer or is not the expected one, or BMP390_ERR_BUS.
 */
static bmp390_status_t check_chip(bmp390_t *dev)
{
    uint8_t id = 0U;
    bmp390_status_t status = read_regs(dev, BMP390_REG_ID, &id, 1U);

    /* A NACK arrives here as BMP390_ERR_NOT_FOUND: nobody answers at this address. */
    if (status != BMP390_OK) {
        return status;
    }
    if (id != BMP390_CHIP_ID) {
        return BMP390_ERR_NOT_FOUND; /* Something answers, but it is not this chip. */
    }

    dev->chip_id = id;
    return BMP390_OK;
}

/**
 * @brief Brings the chip to a known state, whatever state it was in before.
 * @param[in] dev Instance with the interfaces already copied.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK), BMP390_ERR_BUS or BMP390_ERR_TIMEOUT when the reset did not finish.
 * @note The flag that tells the reset is complete is cleared when read and is also set after power-on, so it is read
 *       once before the reset to clear it: otherwise an old flag would look like a finished reset.
 */
static bmp390_status_t reset_chip(const bmp390_t *dev)
{
    uint8_t event = 0U;
    bmp390_status_t status = read_regs(dev, BMP390_REG_EVENT, &event, 1U);

    if (status != BMP390_OK) {
        return status;
    }

    const uint8_t command[2] = {BMP390_REG_CMD, BMP390_CMD_SOFT_RESET};

    status = write_regs(dev, command, sizeof(command));
    if (status != BMP390_OK) {
        return status;
    }

    /* The datasheet gives no reset time: wait for the flag, counting checks as the read does. */
    for (uint32_t attempt = 0U; attempt < BMP390_RESET_ATTEMPTS; ++attempt) {
        dev->interfaces.delay_ms(BMP390_RESET_POLL_MS);
        status = read_regs(dev, BMP390_REG_EVENT, &event, 1U);
        if (status != BMP390_OK) {
            return status;
        }
        if ((event & BMP390_EVENT_POR) != 0U) {
            return BMP390_OK;
        }
    }
    return BMP390_ERR_TIMEOUT;
}

/**
 * @brief Returns 2 to the power of an integer exponent, exactly.
 * @param[in] exponent Exponent, from -8 to 65 in the calibration formulas.
 * @return The power of two; the arithmetic is exact because each step is a multiplication or a division by two.
 * @note Written out instead of calling pow() or ldexp(), so the library needs no math library for it.
 */
static double pow2(int exponent)
{
    double value = 1.0;

    for (int i = 0; i < exponent; ++i) {
        value *= 2.0;
    }
    for (int i = 0; i > exponent; --i) {
        value /= 2.0;
    }
    return value;
}

/**
 * @brief Joins two bytes, least significant first, into an unsigned 16-bit value.
 * @param[in] bytes Pointer to the first of the two bytes.
 * @return The value.
 */
static uint16_t u16_le(const uint8_t *bytes)
{
    return (uint16_t)(((uint16_t)bytes[1] << 8) | (uint16_t)bytes[0]);
}

/**
 * @brief Reads the factory calibration of the chip into the instance.
 * @param[in,out] dev Instance with the interfaces already copied.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK) or BMP390_ERR_BUS.
 * @note The conversion of the stored integers to the coefficients is in the datasheet, section 8.4. Each coefficient
 *       is an integer divided by a power of two, so it is exact in double.
 */
static bmp390_status_t read_calib(bmp390_t *dev)
{
    uint8_t raw[BMP390_CALIB_LENGTH] = {0};
    bmp390_status_t status = read_regs(dev, BMP390_REG_CALIB, raw, sizeof(raw));

    if (status != BMP390_OK) {
        return status;
    }

    /* Sizes and signs follow the datasheet table 24: the 16-bit ones are least significant byte first. */
    dev->calib.par_t1 = (double)u16_le(&raw[0]) / pow2(-8);
    dev->calib.par_t2 = (double)u16_le(&raw[2]) / pow2(30);
    dev->calib.par_t3 = (double)(int8_t)raw[4] / pow2(48);
    dev->calib.par_p1 = ((double)(int16_t)u16_le(&raw[5]) - pow2(14)) / pow2(20);
    dev->calib.par_p2 = ((double)(int16_t)u16_le(&raw[7]) - pow2(14)) / pow2(29);
    dev->calib.par_p3 = (double)(int8_t)raw[9] / pow2(32);
    dev->calib.par_p4 = (double)(int8_t)raw[10] / pow2(37);
    dev->calib.par_p5 = (double)u16_le(&raw[11]) / pow2(-3);
    dev->calib.par_p6 = (double)u16_le(&raw[13]) / pow2(6);
    dev->calib.par_p7 = (double)(int8_t)raw[15] / pow2(8);
    dev->calib.par_p8 = (double)(int8_t)raw[16] / pow2(15);
    dev->calib.par_p9 = (double)(int16_t)u16_le(&raw[17]) / pow2(48);
    dev->calib.par_p10 = (double)(int8_t)raw[19] / pow2(48);
    dev->calib.par_p11 = (double)(int8_t)raw[20] / pow2(65);
    return BMP390_OK;
}

/**
 * @brief Tells whether every field of a configuration is inside its range.
 * @param[in] config Configuration to check; not NULL.
 * @return true if the configuration can be applied.
 */
static bool config_valid(const bmp390_config_t *config)
{
    return ((uint32_t)config->oversampling_pressure <= (uint32_t)BMP390_OVERSAMPLING_X32) &&
           ((uint32_t)config->oversampling_temperature <= (uint32_t)BMP390_OVERSAMPLING_X32);
}

/**
 * @brief Writes a configuration to the chip, reads it back and, if it matches, keeps it in the instance.
 * @param[in,out] dev    Instance with the interfaces already copied.
 * @param[in]     config Valid configuration to apply.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK) or BMP390_ERR_BUS (also when what was read back is not what was
 *         written).
 * @note Both oversampling fields are in the same register, so one update_bits() call writes them together.
 */
static bmp390_status_t apply_config(bmp390_t *dev, const bmp390_config_t *config)
{
    uint8_t mask = (uint8_t)(BMP390_OSR_P_MASK | BMP390_OSR_T_MASK);
    uint8_t value = (uint8_t)(((uint32_t)config->oversampling_pressure << BMP390_OSR_P_SHIFT) |
                              ((uint32_t)config->oversampling_temperature << BMP390_OSR_T_SHIFT));
    uint8_t readback = 0U;

    /* One read-modify-write for the whole register: the fields change together and the other bits are kept. */
    bmp390_status_t status = update_bits(dev, BMP390_REG_CONFIG, mask, value);

    if (status != BMP390_OK) {
        return status;
    }

    /* Read back what the chip kept: a write that was ignored must not look like a success. */
    status = read_regs(dev, BMP390_REG_CONFIG, &readback, 1U);
    if (status != BMP390_OK) {
        return status;
    }
    if ((readback & mask) != value) {
        return BMP390_ERR_BUS;
    }

    dev->config = *config;
    return BMP390_OK;
}

/**
 * @brief Puts the chip at rest.
 * @param[in] dev Initialized instance.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK) or BMP390_ERR_BUS.
 */
static bmp390_status_t power_down(const bmp390_t *dev)
{
    const uint8_t command[2] = {BMP390_REG_CONTROL, BMP390_CMD_SLEEP};

    /* Sleep mode with both sensors off: no measurement is left running. */
    return write_regs(dev, command, sizeof(command));
}

/**
 * @brief Asks the chip to start one measurement.
 * @param[in] dev Initialized instance.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK) or BMP390_ERR_BUS.
 */
static bmp390_status_t start_measurement(const bmp390_t *dev)
{
    const uint8_t command[2] = {BMP390_REG_CONTROL, BMP390_CMD_START};

    return write_regs(dev, command, sizeof(command));
}

/**
 * @brief Compensates the temperature (datasheet 8.5).
 * @param[in] raw   Raw temperature, 24 bits.
 * @param[in] calib Factory calibration.
 * @return Temperature in degrees Celsius; it is also the t_lin that the pressure compensation needs.
 */
static double compensate_temperature(double raw, const bmp390_calib_t *calib)
{
    double partial1 = raw - calib->par_t1;
    double partial2 = partial1 * calib->par_t2;

    return partial2 + (partial1 * partial1) * calib->par_t3;
}

/**
 * @brief Compensates the pressure (datasheet 8.6).
 * @param[in] raw   Raw pressure, 24 bits.
 * @param[in] t_lin Compensated temperature, from compensate_temperature().
 * @param[in] calib Factory calibration.
 * @return Pressure in pascals.
 */
static double compensate_pressure(double raw, double t_lin, const bmp390_calib_t *calib)
{
    double t2 = t_lin * t_lin;
    double t3 = t2 * t_lin;
    double out1 = calib->par_p5 + (calib->par_p6 * t_lin) + (calib->par_p7 * t2) + (calib->par_p8 * t3);
    double out2 = raw * (calib->par_p1 + (calib->par_p2 * t_lin) + (calib->par_p3 * t2) + (calib->par_p4 * t3));
    double out3 = ((raw * raw) * (calib->par_p9 + (calib->par_p10 * t_lin))) + ((raw * raw * raw) * calib->par_p11);

    return out1 + out2 + out3;
}

/**
 * @brief Reads the result if the chip already has it.
 * @param[in]  dev   Initialized instance.
 * @param[out] out   Receives the converted result when ready is set to true.
 * @param[out] ready Set to false while the chip is still measuring.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK) or BMP390_ERR_BUS; the chip sends no checksum, so never
 *         BMP390_ERR_CRC.
 */
static bmp390_status_t fetch_result(const bmp390_t *dev, bmp390_data_t *out, bool *ready)
{
    uint8_t flags = 0U;
    uint8_t raw[BMP390_DATA_LENGTH] = {0};
    bmp390_status_t status = read_regs(dev, BMP390_REG_STATUS, &flags, 1U);

    if (status != BMP390_OK) {
        return status;
    }
    if ((flags & BMP390_STATUS_READY) != BMP390_STATUS_READY) {
        *ready = false; /* Still measuring: ask again after the poll interval. */
        return BMP390_OK;
    }

    /* One burst for the six bytes, so the pressure and the temperature belong to the same measurement. */
    status = read_regs(dev, BMP390_REG_DATA, raw, sizeof(raw));
    if (status != BMP390_OK) {
        return status;
    }

    /* Each value has 24 bits, least significant byte first: pressure first, then temperature. */
    uint32_t raw_pressure = ((uint32_t)raw[2] << 16) | ((uint32_t)raw[1] << 8) | (uint32_t)raw[0];
    uint32_t raw_temperature = ((uint32_t)raw[5] << 16) | ((uint32_t)raw[4] << 8) | (uint32_t)raw[3];
    double t_lin = compensate_temperature((double)raw_temperature, &dev->calib);
    double pressure = compensate_pressure((double)raw_pressure, t_lin, &dev->calib);

    out->temperature_c = (float)t_lin;
    out->pressure_pa = (float)pressure;
    *ready = true;
    return BMP390_OK;
}

/**
 * @brief Starts a measurement and checks for the result until it arrives or the attempts run out.
 * @param[in]  dev      Initialized instance.
 * @param[out] out      Receives the result only when BMP390_OK is returned.
 * @param[in]  attempts Number of checks, each one after BMP390_POLL_MS.
 * @return BMP390_OK, BMP390_ERR_NOT_FOUND (NACK), BMP390_ERR_BUS or BMP390_ERR_TIMEOUT.
 */
static bmp390_status_t measure(const bmp390_t *dev, bmp390_data_t *out, uint32_t attempts)
{
    uint8_t old[BMP390_DATA_LENGTH] = {0};

    /* A data ready flag is cleared only when its data registers are read (datasheet 4.3.4). A measurement that ended
     * after a timeout, or whose read failed, would still be flagged and be taken for the new one: read it and throw
     * it away first. */
    bmp390_status_t status = read_regs(dev, BMP390_REG_DATA, old, sizeof(old));

    if (status != BMP390_OK) {
        return status;
    }

    status = start_measurement(dev);
    if (status != BMP390_OK) {
        return status;
    }

    /* Count the checks instead of reading a clock: the library needs no time source, only delay_ms. */
    for (uint32_t attempt = 0U; attempt < attempts; ++attempt) {
        bool ready = false;

        dev->interfaces.delay_ms(BMP390_POLL_MS);
        status = fetch_result(dev, out, &ready);
        if (status != BMP390_OK) {
            return status; /* A bus failure ends the wait at once. */
        }
        if (ready) {
            return BMP390_OK;
        }
    }
    return BMP390_ERR_TIMEOUT;
}

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

bmp390_status_t bmp390_init(bmp390_t *dev, const bmp390_interfaces_t *interfaces)
{
    if (dev == NULL || interfaces == NULL || !interfaces_valid(interfaces)) {
        return BMP390_ERR_ARG;
    }

    /* Copy first: interfaces may point to the copy stored in dev, which the memset below would clear. */
    const bmp390_interfaces_t copy = *interfaces;

    /* Do not trust the previous content of the instance. */
    memset(dev, 0, sizeof(*dev));
    dev->interfaces = copy;

    bmp390_status_t status = check_chip(dev);

    if (status == BMP390_OK) {
        status = reset_chip(dev);
    }

    if (status == BMP390_OK) {
        status = read_calib(dev);
    }

    if (status == BMP390_OK) {
        bmp390_config_t config = bmp390_config_default();

        status = apply_config(dev, &config);
    }

    if (status != BMP390_OK) {
        return status; /* The instance stays not initialized; calling init again is the recovery. */
    }

    dev->initialized = true;
    return BMP390_OK;
}

bmp390_status_t bmp390_deinit(bmp390_t *dev)
{
    if (dev == NULL) {
        return BMP390_ERR_ARG;
    }

    bmp390_status_t status = BMP390_OK;

    /* Only touch the chip if the instance was initialized; otherwise there is nothing to put at rest. */
    if (dev->initialized) {
        status = power_down(dev);
    }

    /* Clear the instance in any case, so it cannot be used by mistake after the deinit. */
    memset(dev, 0, sizeof(*dev));
    return status;
}

bmp390_status_t bmp390_read(bmp390_t *dev, bmp390_data_t *data, uint32_t timeout_ms)
{
    if (dev == NULL || data == NULL) {
        return BMP390_ERR_ARG;
    }
    if (!dev->initialized) {
        return BMP390_ERR_NOT_INIT;
    }

    /* The previous result stops counting as soon as a new read starts. */
    dev->data_valid = false;

    /* The timeout is the wait for the conversion, converted to a number of checks. It rounds up, so the wait is never
     * shorter than asked. */
    uint32_t limit_ms = (timeout_ms == BMP390_TIMEOUT_DEFAULT) ? BMP390_TIMEOUT_DEFAULT_MS : timeout_ms;
    uint32_t attempts = limit_ms / BMP390_POLL_MS;
    bmp390_data_t local = {0};

    if ((limit_ms % BMP390_POLL_MS) != 0U) {
        ++attempts;
    }

    bmp390_status_t status = measure(dev, &local, attempts);

    if (status != BMP390_OK) {
        return status;
    }

    /* All or nothing: the result is stored and returned only when the whole read worked. */
    dev->data = local;
    dev->data_valid = true;
    *data = local;
    return BMP390_OK;
}

bool bmp390_has_valid_data(const bmp390_t *dev)
{
    /* True only for an initialized instance whose last read worked. */
    return (dev != NULL) && dev->initialized && dev->data_valid;
}

float bmp390_get_temperature_c(const bmp390_t *dev)
{
    /* NaN, and not zero, tells "no valid data" apart from a real reading. */
    return bmp390_has_valid_data(dev) ? dev->data.temperature_c : NAN;
}

float bmp390_get_pressure_pa(const bmp390_t *dev)
{
    /* NaN, and not zero, tells "no valid data" apart from a real reading. */
    return bmp390_has_valid_data(dev) ? dev->data.pressure_pa : NAN;
}

bmp390_status_t bmp390_get_info(const bmp390_t *dev, bmp390_info_t *info)
{
    if (dev == NULL || info == NULL) {
        return BMP390_ERR_ARG;
    }

    /* The fixed part does not depend on the instance. */
    info->library_name = BMP390_LIBRARY_NAME;
    info->library_version = BMP390_VERSION_STRING;
    info->chip_name = BMP390_CHIP_NAME;

    /* The part of the instance is zero until the init succeeded, so a failed init shows "not initialized". */
    info->initialized = dev->initialized;
    info->chip_id = dev->initialized ? dev->chip_id : 0U;
    info->config = dev->config; /* Zero until the init succeeded. */
    return BMP390_OK;
}

bmp390_config_t bmp390_config_default(void)
{
    /* Pressure x8 and temperature x1: the pressure is the quantity that benefits from the averaging (datasheet 3.4.4),
     * and one conversion of about 19 ms is no problem at the low reading rate of a weather application. */
    bmp390_config_t config = {.oversampling_pressure = BMP390_OVERSAMPLING_X8,
                              .oversampling_temperature = BMP390_OVERSAMPLING_X1};

    return config;
}

bmp390_status_t bmp390_configure(bmp390_t *dev, const bmp390_config_t *config)
{
    if (dev == NULL || config == NULL || !config_valid(config)) {
        return BMP390_ERR_ARG;
    }
    if (!dev->initialized) {
        return BMP390_ERR_NOT_INIT;
    }

    /* On a failure the chip may be half configured while the instance keeps the old configuration: init recovers. */
    return apply_config(dev, config);
}

const char *bmp390_status_name(bmp390_status_t status)
{
    switch (status) {
    case BMP390_OK:
        return "BMP390_OK";
    case BMP390_ERR_ARG:
        return "BMP390_ERR_ARG";
    case BMP390_ERR_NOT_INIT:
        return "BMP390_ERR_NOT_INIT";
    case BMP390_ERR_NOT_FOUND:
        return "BMP390_ERR_NOT_FOUND";
    case BMP390_ERR_BUS:
        return "BMP390_ERR_BUS";
    case BMP390_ERR_TIMEOUT:
        return "BMP390_ERR_TIMEOUT";
    case BMP390_ERR_CRC:
        return "BMP390_ERR_CRC";
    default:
        return "BMP390_UNKNOWN";
    }
}
