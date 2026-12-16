/**
 * @file
 * @brief Internal helpers shared by the EB5.1 environment test suites.
 *
 * The precision suites intentionally exercise the public APIs independently:
 * they cannot silently pass by forwarding float or long double through double.
 * Keeping this header private prevents test helpers becoming exported BBTC API.
 */
#ifndef BBTC_EB_ENVIRONMENT_COMPOSITION_TEST_INTERNAL_H
#define BBTC_EB_ENVIRONMENT_COMPOSITION_TEST_INTERNAL_H

#include <bbtc/bbtc.h>

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

/**
 * @brief Report a failed test expression and stop only the current test.
 *
 * A single assertion macro preserves the source location and the original
 * expression, without generating any test functions or hiding control flow.
 */
#define REQUIRE(expression)                                              \
    do                                                                   \
    {                                                                    \
        if (!(expression))                                               \
        {                                                                \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expression); \
            return EXIT_FAILURE;                                         \
        }                                                                \
    } while (0)

/** @brief Run all native-float provider, validation, and composition tests. */
int bbtc_test_environment_composition_float(void);

/** @brief Run all native-double provider, validation, and composition tests. */
int bbtc_test_environment_composition_double(void);

/** @brief Run all native-long-double provider, validation, and composition tests. */
int bbtc_test_environment_composition_long_double(void);

#endif /* BBTC_EB_ENVIRONMENT_COMPOSITION_TEST_INTERNAL_H */
