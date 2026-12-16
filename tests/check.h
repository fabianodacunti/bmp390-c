/*******************************************************************************
 * @file   check.h
 * @brief  Tiny check macro and counter shared by the tests.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

#ifndef CHECK_H
#define CHECK_H

#ifdef __cplusplus
extern "C" {
#endif

/* *****************************************************************************
 * Public Macros
 ******************************************************************************/

/** @brief Counts a failure and prints it when the condition is false. */
#define CHECK(condition)                                                                                               \
    do {                                                                                                               \
        if (!(condition)) {                                                                                            \
            check_fail(__LINE__, #condition);                                                                          \
        }                                                                                                              \
    } while (0)

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

/**
 * @brief Counts one failed check and prints where it happened.
 * @param[in] line Line of the check.
 * @param[in] text Text of the condition that was false.
 */
void check_fail(int line, const char *text);

/**
 * @brief Prints the result of a test program.
 * @param[in] name Name of the test program.
 * @return 0 when every check passed, 1 otherwise; to be returned by main().
 */
int check_report(const char *name);

#ifdef __cplusplus
}
#endif

#endif /* CHECK_H */
