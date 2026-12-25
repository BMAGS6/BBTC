/**
 * @file
 * @brief Drag-1b3b Cd(Mach) adapter black-box regression tests.
 *
 * These manufactured coefficients are illustrative numbers, NOT a standard
 * projectile drag law, model calibration, or a usable firing solution.
 * The suite tests the adapter's semantic and arithmetic boundary without
 * introducing any JBM or other third-party dataset into the repository.
 *
 * The identical cases execute independently for float, double, long double;
 * errors must leave an exact positive zero, and the supplied table must never
 * be modified. Existing Drag-1b1 tests retain responsibility for extreme
 * floating-point cases within the general numerical interpolator.
 */
#include <bbtc/external_ballistics/reference_drag_cd_table.h>

#include <math.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

/** @brief Fail immediately with a precise file, line, and assertion string. */
#define REQUIRE(TEST)                                                       \
    do                                                                      \
    {                                                                       \
        if (!(TEST))                                                        \
        {                                                                   \
            fprintf(stderr, "%s:%d: check failed: %s\n",                    \
                    __FILE__, __LINE__, #TEST);                             \
            return 0;                                                       \
        }                                                                   \
    } while (0)

/**
 * @brief Generate and run an identical native-family contract battery.
 *
 * The exact binary fractions make expected values independent of decimal
 * rounding. The three-node table ensures we exercise segment selection as
 * well as the two-node generic-kernel handoff. Failure precedence deliberately
 * tests conflicting problems rather than only one invalid input at a time.
 */
#define DEFINE_TEST(SUFFIX, SCALAR, NODE)                                           \
    static int test_##SUFFIX(void)                                                 \
    {                                                                              \
        NODE nodes[3] =                                                           \
        {                                                                          \
            {(SCALAR)0.0, (SCALAR)0.25},                                           \
            {(SCALAR)1.0, (SCALAR)0.50},                                           \
            {(SCALAR)2.0, (SCALAR)0.75}                                            \
        };                                                                         \
        const NODE original[3] =                                                   \
        {                                                                          \
            {(SCALAR)0.0, (SCALAR)0.25},                                           \
            {(SCALAR)1.0, (SCALAR)0.50},                                           \
            {(SCALAR)2.0, (SCALAR)0.75}                                            \
        };                                                                         \
        const bbtc_eb_reference_drag_quantity_e cd =                               \
            BBTC_EB_REFERENCE_DRAG_QUANTITY_CD;                                    \
        SCALAR result = (SCALAR)42;                                                 \
                                                                                   \
        /* Endpoints, interior knots, and both adjacent segments. */               \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)0, &result) == BBTC_STATUS_SUCCESS);              \
        REQUIRE(result == (SCALAR)0.25);                                            \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)1, &result) == BBTC_STATUS_SUCCESS);              \
        REQUIRE(result == (SCALAR)0.50);                                            \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)2, &result) == BBTC_STATUS_SUCCESS);              \
        REQUIRE(result == (SCALAR)0.75);                                            \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)0.5, &result) == BBTC_STATUS_SUCCESS);            \
        REQUIRE(result == (SCALAR)0.375);                                           \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)1.5, &result) == BBTC_STATUS_SUCCESS);            \
        REQUIRE(result == (SCALAR)0.625);                                           \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, -(SCALAR)0.0, &result) == BBTC_STATUS_SUCCESS);           \
        REQUIRE(result == (SCALAR)0.25);                                            \
        for (size_t i = 0; i < 3; ++i)                                               \
        {                                                                          \
            REQUIRE(nodes[i].mach == original[i].mach);                             \
            REQUIRE(nodes[i].ordinate == original[i].ordinate);                     \
        }                                                                          \
                                                                                   \
        /* Invalid pointer and extent take priority over semantic tags. */         \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)1, NULL) == BBTC_STATUS_INVALID_ARGUMENT);        \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, NULL, 3, (SCALAR)1, &result) == BBTC_STATUS_INVALID_ARGUMENT);       \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
        result = (SCALAR)42;                                                         \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 1, (SCALAR)NAN, &result) == BBTC_STATUS_INVALID_ARGUMENT);    \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, SIZE_MAX, (SCALAR)1, &result) ==                              \
            BBTC_STATUS_INVALID_ARGUMENT);                                          \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
                                                                                   \
        /* Reject G-function and unknown tags before consulting numeric data. */    \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            BBTC_EB_REFERENCE_DRAG_QUANTITY_HISTORICAL_G, nodes, 3,                 \
            (SCALAR)1, &result) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);        \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            BBTC_EB_REFERENCE_DRAG_QUANTITY_UNKNOWN, nodes, 3,                     \
            (SCALAR)1, &result) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);        \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
                                                                                   \
        /* A NaN query has priority over an otherwise invalid complete table. */    \
        nodes[2].ordinate = (SCALAR)INFINITY;                                       \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)NAN, &result) == BBTC_STATUS_NAN_INPUT);           \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
        nodes[2].ordinate = (SCALAR)0.75;                                           \
                                                                                   \
        /* Full-table validation catches a bad node outside selected segment. */   \
        nodes[2].ordinate = (SCALAR)NAN;                                            \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)0.25, &result) == BBTC_STATUS_NAN_INPUT);          \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
        nodes[2].ordinate = (SCALAR)INFINITY;                                       \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)0.25, &result) == BBTC_STATUS_NONFINITE_INPUT);    \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
        nodes[2].ordinate = (SCALAR)0.75;                                           \
                                                                                   \
        /* Table errors precede infinite queries by documented policy. */          \
        nodes[2].ordinate = (SCALAR)0;                                              \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)INFINITY, &result) == BBTC_STATUS_OUTSIDE_DOMAIN); \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
        nodes[2].ordinate = (SCALAR)0.75;                                           \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)INFINITY, &result) == BBTC_STATUS_NONFINITE_INPUT);\
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
                                                                                   \
        /* Negative Mach and nonpositive ordinates cannot represent Cd data. */    \
        nodes[0].mach = (SCALAR)-1;                                                 \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)1, &result) == BBTC_STATUS_OUTSIDE_DOMAIN);        \
        nodes[0].mach = (SCALAR)0;                                                  \
        nodes[1].ordinate = (SCALAR)-0.25;                                          \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)1, &result) == BBTC_STATUS_OUTSIDE_DOMAIN);        \
        nodes[1].ordinate = (SCALAR)0.5;                                            \
                                                                                   \
        /* Duplicates and inversions are rejected, never sorted or merged. */       \
        nodes[2].mach = nodes[1].mach;                                             \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)0.5, &result) ==                                  \
            BBTC_STATUS_INCONSISTENT_CONFIGURATION);                                \
        nodes[2].mach = (SCALAR)0.5;                                               \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)0.5, &result) ==                                  \
            BBTC_STATUS_INCONSISTENT_CONFIGURATION);                                \
        nodes[2].mach = (SCALAR)2;                                                 \
                                                                                   \
        /* No extrapolation or endpoint clamping; all failures are +0. */           \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)-0.125, &result) == BBTC_STATUS_OUTSIDE_DOMAIN);    \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
        REQUIRE(bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                 \
            cd, nodes, 3, (SCALAR)2.125, &result) == BBTC_STATUS_OUTSIDE_DOMAIN);     \
        REQUIRE(result == (SCALAR)0 && !signbit(result));                           \
                                                                                   \
        return 1;                                                                  \
    }

DEFINE_TEST(float, float, bbtc_eb_reference_drag_node_float_t)
DEFINE_TEST(double, double, bbtc_eb_reference_drag_node_double_t)
DEFINE_TEST(long_double, long double, bbtc_eb_reference_drag_node_long_double_t)

#undef DEFINE_TEST

/** @brief Run the full native-family battery; any failure aborts this test. */
int main(void)
{
    if (!test_float() || !test_double() || !test_long_double())
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
