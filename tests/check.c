/*******************************************************************************
 * @file   check.c
 * @brief  Implementation of the check counter shared by the tests.
 *
 * @author Fabiano Bozzi D'Acunti
 * @copyright SPDX-License-Identifier: MIT
 ******************************************************************************/

/* *****************************************************************************
 * Includes
 ******************************************************************************/
#include "check.h"

#include <stdio.h>

/* *****************************************************************************
 * Private Variables
 ******************************************************************************/

/** @brief Number of failed checks. */
static int failures = 0;

/* *****************************************************************************
 * Public Functions
 ******************************************************************************/

void check_fail(int line, const char *text)
{
    printf("FAIL line %d: %s\n", line, text);
    ++failures;
}

int check_report(const char *name)
{
    if (failures == 0) {
        printf("%s: all checks passed\n", name);
        return 0;
    }
    printf("%s: %d check(s) failed\n", name, failures);
    return 1;
}
