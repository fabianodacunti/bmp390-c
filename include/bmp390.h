/*******************************************************************************
 * @file   bmp390.h
 * @brief  Driver for the Bosch BMP390 barometric pressure and temperature sensor, on I2C or SPI.
 *
 * The library reads the pressure, in pascals, and the temperature, in degrees Celsius, in forced mode: each call to
 * bmp390_read() starts one conversion, waits for it and returns both values, compensated with the factory calibration
 * that the library reads from the chip at init. The oversampling of each quantity is configurable. The normal mode,
 * the output filter, the FIFO and the interrupt pin are not used. The library has no platform code: the bus transfer
 * function and the delay come from the caller, through bmp390_interfaces_t.
 *
 * @note   Datasheet: Bosch Sensortec, BMP390 Datasheet, BST-BMP390-DS002-07, revision 1.7 (March 2021), checked on
 *         2026-11-27.
 * @note   One instance per chip. No dynamic memory. C99 only. I2C and SPI are not validated on hardware yet.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

/**
 * @defgroup bmp390_contract Contract of the bmp390 library
 *
 * - Bus: exactly one bus member of bmp390_interfaces_t is set.
 * - I2C transfer function (i2c_transfer, of type bmp390_transfer_fn):
 *   - The tx bytes include the register address. Reading a register: tx is the address of the register.
 *   - OK only if every byte was transferred; from 1 to N bytes per call.
 *   - Writing then reading is one call with both lengths above zero (repeated start). The chip also accepts a stop
 *     between the address and the read (datasheet 5.2.2), so a platform without repeated start can do it in two steps.
 *   - The I2C address is inside the context (adapter side). Possible addresses: BMP390_I2C_ADDR_LOW and
 *     BMP390_I2C_ADDR_HIGH. Fastest clock: BMP390_I2C_MAX_HZ, which only counts in high speed mode; a host without
 *     that mode uses up to 400 kHz (fast mode).
 * - SPI transfer function (spi_transfer, of type bmp390_transfer_fn):
 *   - It sends the tx bytes and then reads rx_length bytes, with the chip select active during the whole call.
 *   - The framing of the chip (read bit, dummy byte) is inside the library: the caller sees the I2C contract.
 *   - The chip select and the SPI mode are the platform's job, inside the context. Required mode: BMP390_SPI_MODE.
 *     Fastest clock: BMP390_SPI_MAX_HZ.
 * - Largest transaction: 2 bytes sent and 21 bytes read per call over I2C (the factory calibration), or 1 byte sent
 *   and 22 read over SPI (the dummy byte included); the adapter must accept at least these sizes.
 * - Error codes: the convention of BMP390_BUS_* below, defined in this header. A NACK is reported as
 *   BMP390_ERR_NOT_FOUND, any other bus problem as BMP390_ERR_BUS.
 * - Interfaces: delay_ms is required and so is exactly one bus member; a null required pointer makes
 *   bmp390_init() return BMP390_ERR_ARG. There are no optional members.
 * - Context: the same for every call, may be NULL, owned by the caller and alive until bmp390_deinit().
 * - Timeout: unit ms; BMP390_TIMEOUT_DEFAULT_MS = 200, which covers the longest conversion (oversampling x32 in both
 *   quantities, about 130 ms, datasheet 3.9.2); it measures the wait for the conversion, not the bus, and it is counted
 *   in checks, each one after a delay_ms() call; maximum blocking time: bmp390_read() up to the timeout, bmp390_init()
 *   up to 20 ms waiting for the reset, and the other functions only the bus time.
 * - Configuration: bmp390_init() always applies bmp390_config_default(), so after a recovery call bmp390_init()
 *   the caller applies its own choices again with bmp390_configure(). bmp390_configure() validates, writes, reads
 *   back and, only if everything worked, replaces the configuration of the instance.
 * - Tasks: one task per instance; different instances are independent if the adapter serializes the bus.
 * - Life cycle: the caller zeroes the instance (bmp390_t dev = {0};); bmp390_init() does I/O, zeroes it again,
 *   works with the chip in any state and may be repeated, also with the interfaces stored in the instance (it is
 *   the recovery); bmp390_deinit() turns both sensors off and sets the sleep mode, and it does not close the bus.
 * - Results: fields with unit and range; bmp390_read() delivers the result in the parameter and stores it; the
 *   accessors return the value of the last read if it worked, NaN otherwise; bmp390_has_valid_data() tells
 *   whether the last read worked; the age is up to the application.
 * - delay_ms: required because this library waits; takes no context; it must wait at least the time asked
 *   (rounding up to the platform tick), may block or yield to an RTOS, and the timeout of bmp390_read() relies on it.
 * - Example: below (the same as examples/esp_idf/main/main.c); the only dependency of the library is C99.
 *
 * @par Example
 * @code
 * #include <stdio.h>
 *
 * #include "adapter.h"
 * #include "bmp390.h"
 *
 * void app_main(void)
 * {
 *     i2c_master_bus_config_t bus_config = {
 *         .i2c_port = I2C_NUM_0,
 *         .sda_io_num = GPIO_NUM_8,
 *         .scl_io_num = GPIO_NUM_9,
 *         .clk_source = I2C_CLK_SRC_DEFAULT,
 *         .glitch_ignore_cnt = 7,
 *         .flags.enable_internal_pullup = true,
 *     };
 *     i2c_master_bus_handle_t i2c_bus = NULL;
 *     adapter_i2c_t bus = {0};
 *     bmp390_t dev = {0};
 *     bmp390_data_t data = {0};
 *
 *     if (i2c_new_master_bus(&bus_config, &i2c_bus) != ESP_OK ||
 *         adapter_i2c_init(&bus, i2c_bus, BMP390_I2C_ADDR_LOW, 400000U, ADAPTER_I2C_TIMEOUT_DEFAULT_MS) != ESP_OK) {
 *         printf("bus not created\n");
 *         return;
 *     }
 *
 *     bmp390_interfaces_t interfaces = {ADAPTER_I2C_INTERFACES(&bus), .delay_ms = adapter_delay_ms};
 *
 *     if (bmp390_init(&dev, &interfaces) != BMP390_OK) {
 *         printf("chip not found\n");
 *         return;
 *     }
 *     if (bmp390_read(&dev, &data, BMP390_TIMEOUT_DEFAULT) == BMP390_OK) {
 *         printf("%.2f C, %.1f Pa\n", (double)data.temperature_c, (double)data.pressure_pa);
 *     }
 * }
 * @endcode
 */

#ifndef BMP390_H
#define BMP390_H

#ifdef __cplusplus
extern "C" {
#endif

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* *****************************************************************************
 * Public Macros
 ******************************************************************************/

/** @brief Marks a function whose returned status must not be ignored (warning only on GCC and Clang). */
#if defined(__GNUC__)
#define BMP390_NODISCARD __attribute__((warn_unused_result))
#else
#define BMP390_NODISCARD
#endif

/** @brief Major version of the library; the version macros are equal to the repository tag. */
#define BMP390_VERSION_MAJOR (0U)
/** @brief Minor version of the library. */
#define BMP390_VERSION_MINOR (1U)
/** @brief Patch version of the library. */
#define BMP390_VERSION_PATCH (1U)
/** @brief Version of the library as text; no parentheses, so it can be joined to other strings. */
#define BMP390_VERSION_STRING "0.1.1"

/** @brief Value an injected bus function returns when every byte was transferred. */
#define BMP390_BUS_OK (0)
/** @brief Value an injected bus function returns for an invalid argument. */
#define BMP390_BUS_ERR_ARG (1)
/** @brief Value an injected bus function returns when the chip did not answer (NACK). */
#define BMP390_BUS_ERR_NACK (2)
/** @brief Value an injected bus function returns when the bus timed out or was busy. */
#define BMP390_BUS_ERR_TIMEOUT (3)
/** @brief Value an injected bus function returns for any other problem. */
#define BMP390_BUS_ERR_OTHER (4)

/** @brief First possible I2C address of the chip, 7 bits: the SDO pin to ground (datasheet 5.2). */
#define BMP390_I2C_ADDR_LOW (0x76U)
/** @brief Second possible I2C address, 7 bits: the SDO pin to the supply of the interface (datasheet 5.2). */
#define BMP390_I2C_ADDR_HIGH (0x77U)
/**
 * @brief Fastest I2C clock the chip accepts, in Hz: 3.4 MHz (datasheet table 50), reached only in high speed mode, with
 *        a host that runs the protocol of that mode. Without it, use up to 400 kHz (fast mode).
 */
#define BMP390_I2C_MAX_HZ (3400000U)

/** @brief SPI mode the library needs, from 0 to 3: the chip accepts modes 0 and 3 (datasheet 5.3). */
#define BMP390_SPI_MODE (0U)
/** @brief Fastest SPI clock the chip accepts, in Hz: 10 MHz (datasheet table 51). */
#define BMP390_SPI_MAX_HZ (10000000U)

/** @brief Pass as timeout_ms to bmp390_read() to use the default timeout of the library. */
#define BMP390_TIMEOUT_DEFAULT (0U)
/** @brief Default timeout used when BMP390_TIMEOUT_DEFAULT is passed, in ms: the longest conversion plus a margin. */
#define BMP390_TIMEOUT_DEFAULT_MS (200U)

/* *****************************************************************************
 * Public Types
 ******************************************************************************/

/** @brief Result of a library operation. */
typedef enum {
    BMP390_OK = 0,        /**< Operation completed. */
    BMP390_ERR_ARG,       /**< Null pointer or value out of range. */
    BMP390_ERR_NOT_INIT,  /**< Instance not initialized. */
    BMP390_ERR_NOT_FOUND, /**< The chip did not answer (NACK), or answered with a wrong identification. */
    BMP390_ERR_BUS,       /**< Bus failure. */
    BMP390_ERR_TIMEOUT,   /**< The reset or the measurement did not finish in the given time. */
    BMP390_ERR_CRC        /**< Checksum of the data did not match; this chip sends none, so it never happens. */
} bmp390_status_t;

/**
 * @brief Waits for the given time.
 * @param[in] ms Time to wait, in ms; the function waits at least this long.
 */
typedef void (*bmp390_delay_ms_fn)(uint32_t ms);

/**
 * @brief One transaction with the chip on a bus that sends bytes and then reads bytes (I2C and SPI).
 * @param[in]  context   Pointer given in bmp390_interfaces_t, passed back untouched.
 * @param[in]  tx        Bytes to send (may be NULL when tx_length is 0).
 * @param[in]  tx_length Number of bytes to send.
 * @param[out] rx        Buffer for the bytes to read (may be NULL when rx_length is 0).
 * @param[in]  rx_length Number of bytes to read.
 * @return BMP390_BUS_OK only if every byte was transferred; otherwise a BMP390_BUS_ERR_* value.
 * @note tx_length > 0 and rx_length == 0: write. tx_length == 0 and rx_length > 0: read. Both > 0: write, repeated
 *       start (the bus is not released), read.
 */
typedef int (*bmp390_transfer_fn)(void *context, const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_length);

/** @brief Everything the library needs from the platform. Provide exactly one bus member. */
typedef struct {
    bmp390_delay_ms_fn delay_ms;     /**< Waits for the given time; required. */
    void *context;                   /**< Passed back, untouched, to the bus function; may be NULL. */
    bmp390_transfer_fn i2c_transfer; /**< I2C transaction, or NULL when another bus is used. */
    bmp390_transfer_fn spi_transfer; /**< SPI transaction, or NULL when another bus is used. */
} bmp390_interfaces_t;

/** @brief Samples averaged in one conversion of a quantity; each value is the content of the register field. */
typedef enum {
    BMP390_OVERSAMPLING_X1 = 0, /**< One sample: no oversampling. */
    BMP390_OVERSAMPLING_X2,     /**< Two samples. */
    BMP390_OVERSAMPLING_X4,     /**< Four samples. */
    BMP390_OVERSAMPLING_X8,     /**< Eight samples. */
    BMP390_OVERSAMPLING_X16,    /**< Sixteen samples. */
    BMP390_OVERSAMPLING_X32     /**< Thirty-two samples. */
} bmp390_oversampling_t;

/** @brief Choices of the user. */
typedef struct {
    bmp390_oversampling_t oversampling_pressure;    /**< Samples averaged per pressure conversion. */
    bmp390_oversampling_t oversampling_temperature; /**< Samples averaged per temperature conversion. */
} bmp390_config_t;

/** @brief Factory calibration of the chip, read at init: the coefficients of the compensation (datasheet 8.4). */
typedef struct {
    double par_t1;  /**< Temperature coefficient 1. */
    double par_t2;  /**< Temperature coefficient 2. */
    double par_t3;  /**< Temperature coefficient 3. */
    double par_p1;  /**< Pressure coefficient 1. */
    double par_p2;  /**< Pressure coefficient 2. */
    double par_p3;  /**< Pressure coefficient 3. */
    double par_p4;  /**< Pressure coefficient 4. */
    double par_p5;  /**< Pressure coefficient 5. */
    double par_p6;  /**< Pressure coefficient 6. */
    double par_p7;  /**< Pressure coefficient 7. */
    double par_p8;  /**< Pressure coefficient 8. */
    double par_p9;  /**< Pressure coefficient 9. */
    double par_p10; /**< Pressure coefficient 10. */
    double par_p11; /**< Pressure coefficient 11. */
} bmp390_calib_t;

/** @brief Result of one measurement. */
typedef struct {
    float temperature_c; /**< Temperature, in degrees Celsius; the chip measures from -40 to 85. */
    float pressure_pa;   /**< Pressure, in pascals; the chip measures from 30000 to 125000. */
} bmp390_data_t;

/** @brief One instance of the library, for one chip. Zero it where it is declared: bmp390_t dev = {0}; */
typedef struct {
    bmp390_interfaces_t interfaces; /**< Copy of the platform functions. */
    bool initialized;               /**< True after a successful bmp390_init(); cleared by bmp390_deinit(). */
    uint32_t chip_id;               /**< Identification read from the chip at init. */
    bmp390_data_t data;             /**< Result of the last read; meaningful only while data_valid is true. */
    bool data_valid;                /**< True when the last read succeeded; cleared when a new read starts. */
    bmp390_config_t config;         /**< Configuration in use; zero until the init succeeded. */
    bmp390_calib_t calib;           /**< Factory calibration read at init. */
} bmp390_t;

/** @brief Facts about the library and the state of one instance. */
typedef struct {
    /* Fixed: always filled. */
    const char *library_name;    /**< Name of the library, for example "bmp390". */
    const char *library_version; /**< Version of the library, equal to the repository tag. */
    const char *chip_name;       /**< Name of the chip, for example "BMP390". */
    /* Of the instance: valid only when initialized is true; zero otherwise. */
    bool initialized;       /**< True after a successful bmp390_init(). */
    uint32_t chip_id;       /**< Identification read from the chip at init, for example 0x60. */
    bmp390_config_t config; /**< Configuration in use, valid when initialized is true. */
} bmp390_info_t;

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

/**
 * @brief Initializes an instance and identifies the chip. It may be called again at any time (recovery).
 * @param[out] dev        Instance to initialize. Must not be NULL.
 * @param[in]  interfaces Platform functions; copied. Must not be NULL and must have every required member. It may
 *                        point to the interfaces already stored in dev.
 * @return BMP390_OK on success, BMP390_ERR_ARG for a null or incomplete argument, BMP390_ERR_NOT_FOUND when the
 *         chip does not answer or is not the expected one, BMP390_ERR_BUS for a bus failure, BMP390_ERR_TIMEOUT when
 *         the chip did not finish the reset.
 * @note After a failure the instance stays not initialized. The init resets the chip, so every setting of the chip
 *       goes back to its default, and then applies bmp390_config_default().
 */
BMP390_NODISCARD bmp390_status_t bmp390_init(bmp390_t *dev, const bmp390_interfaces_t *interfaces);

/**
 * @brief Turns both sensors off, sets the sleep mode and marks the instance as not initialized.
 * @param[in,out] dev Instance to release. Must not be NULL.
 * @return BMP390_OK on success, BMP390_ERR_ARG for a null instance, or the status of the bus failure while resting
 *         the chip.
 * @note The instance is cleared even when the chip could not be put at rest. The bus is not closed.
 */
BMP390_NODISCARD bmp390_status_t bmp390_deinit(bmp390_t *dev);

/**
 * @brief Measures the pressure and the temperature in forced mode and waits for the result.
 * @param[in,out] dev        Initialized instance. Must not be NULL.
 * @param[out]    data       Receives the result only when the whole read succeeded. Must not be NULL.
 * @param[in]     timeout_ms Limit of the wait for the conversion, in ms, or BMP390_TIMEOUT_DEFAULT.
 * @return BMP390_OK on success, BMP390_ERR_ARG, BMP390_ERR_NOT_INIT, BMP390_ERR_NOT_FOUND (NACK), BMP390_ERR_BUS or
 *         BMP390_ERR_TIMEOUT when the chip did not finish in time.
 * @note It blocks for up to timeout_ms. A failed read invalidates the stored result and leaves data untouched. The
 *       conversion takes from 5 to 130 ms, depending on the oversampling (datasheet 3.9).
 */
BMP390_NODISCARD bmp390_status_t bmp390_read(bmp390_t *dev, bmp390_data_t *data, uint32_t timeout_ms);

/**
 * @brief Tells whether the last bmp390_read() succeeded, so that the stored result is valid.
 * @param[in] dev Instance to ask.
 * @return true if the most recent bmp390_read() since bmp390_init() returned BMP390_OK; false if it failed, if no read
 *         was done yet, or for a null or not initialized instance.
 */
bool bmp390_has_valid_data(const bmp390_t *dev);

/**
 * @brief Temperature of the last read, in degrees Celsius.
 * @param[in] dev Instance to ask.
 * @return The temperature, or NaN when bmp390_has_valid_data() is false. The age of the value is up to the
 *         application, which timestamps its reads.
 * @note Do not build with -ffast-math (NaN would stop working).
 */
float bmp390_get_temperature_c(const bmp390_t *dev);

/**
 * @brief Pressure of the last read, in pascals.
 * @param[in] dev Instance to ask.
 * @return The pressure, or NaN when bmp390_has_valid_data() is false. The age of the value is up to the application,
 *         which timestamps its reads.
 * @note Do not build with -ffast-math (NaN would stop working).
 */
float bmp390_get_pressure_pa(const bmp390_t *dev);

/**
 * @brief Fills a structure with facts about the library and the state of the instance.
 * @param[in]  dev  Instance; it does not need to be initialized. Must not be NULL.
 * @param[out] info Receives the information. Must not be NULL.
 * @return BMP390_OK or BMP390_ERR_ARG.
 * @note The fixed part is always filled, so it works before bmp390_init() and after one that failed. The part of the
 *       instance is valid only when info->initialized is true. The strings are constants that live as long as the
 *       program. Nothing is printed: the caller prints.
 */
BMP390_NODISCARD bmp390_status_t bmp390_get_info(const bmp390_t *dev, bmp390_info_t *info);

/**
 * @brief Default configuration, to be edited by the caller and given to bmp390_configure().
 * @return The default configuration, the one bmp390_init() applies: pressure x8 and temperature x1.
 */
bmp390_config_t bmp390_config_default(void);

/**
 * @brief Validates a configuration, writes it to the chip and reads it back.
 * @param[in,out] dev    Initialized instance. Must not be NULL.
 * @param[in]     config Configuration to apply. Must not be NULL.
 * @return BMP390_OK, BMP390_ERR_ARG (null or out of range), BMP390_ERR_NOT_INIT, BMP390_ERR_NOT_FOUND (NACK) or
 *         BMP390_ERR_BUS (also when what was read back is not what was written).
 * @note The configuration of the instance changes only when everything worked. After a failure the chip may be
 *       half configured while the instance keeps the old configuration: call bmp390_init() to recover, and then
 *       bmp390_configure() again.
 */
BMP390_NODISCARD bmp390_status_t bmp390_configure(bmp390_t *dev, const bmp390_config_t *config);

/**
 * @brief Name of a status as text, for logs.
 * @param[in] status Status to name.
 * @return A constant string; never NULL.
 */
const char *bmp390_status_name(bmp390_status_t status);

#ifdef __cplusplus
}
#endif

#endif /* BMP390_H */
