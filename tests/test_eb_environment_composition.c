/**
 * @file
 * @brief Driver for the EB5.1 atmosphere/wind composition regression suites.
 *
 * Each precision family lives in its own small translation unit. This driver
 * preserves the single CTest registration and the original test coverage.
 */

#include "eb_environment_composition_test_internal.h"

/** @brief Run all precision-specific suites and stop on the first failure. */
int
main(void)
{
    if (bbtc_test_environment_composition_float() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_test_environment_composition_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_test_environment_composition_long_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
