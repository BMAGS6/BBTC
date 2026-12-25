/**
 * @file
 * @brief Drag-1b1 black-box contract tests for unit-agnostic interpolation.
 *
 * Deliberately uses manufactured numerical data, not historical drag records.
 * Passing these checks grants no scientific qualification to a reference
 * drag model. Run the identical cases in all native floating-point families.
 */

#include <bbtc/numerics/linear_table.h>

#include <fenv.h>
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * @brief Reset observable floating-point flags for the next test operation.
 *
 * ISO C permits platforms without FE_OVERFLOW. Such platforms still execute
 * the numeric/status assertions; only the unavailable sticky-bit assertion
 * is skipped. If clearing FE_ALL_EXCEPT fails, likewise skip only the flag
 * check, without allowing that failure to bypass numeric correctness tests.
 */
static int
clear_fp_exceptions_if_supported(void)
{
#ifdef FE_OVERFLOW
    return feclearexcept(FE_ALL_EXCEPT) == 0;
#else
    return 0;
#endif
}

/** @brief Test the observable FE_OVERFLOW sticky bit, where provided by C. */
static int
no_fp_overflow(void)
{
#ifdef FE_OVERFLOW
    return (fetestexcept(FE_OVERFLOW) & FE_OVERFLOW) == 0;
#else
    return 1;
#endif
}

#define REQUIRE(TEST)                                                        \
    do                                                                       \
    {                                                                        \
        if (!(TEST))                                                         \
        {                                                                    \
            fprintf(stderr, "%s:%d: check failed: %s\n",                     \
                    __FILE__, __LINE__, #TEST);                              \
            return 0;                                                        \
        }                                                                    \
    } while (0)

/**
 * @brief Generate identical functional/error-contract tests for each scalar.
 *
 * In addition to checking status values, check that every failure leaves an
 * exact positive zero. Test failures with multiple invalid inputs to ensure
 * classification does not depend on node order or early binary-search exits.
 */
#define DEFINE_LINEAR_TEST(SUFFIX, SCALAR, NODE_T, BIG, EPS)                     \
    static int test_##SUFFIX(void)                                               \
    {                                                                            \
        NODE_T nodes[] =                                                         \
        {                                                                        \
            {(SCALAR)-2, (SCALAR)-6},                                            \
            {(SCALAR)0, (SCALAR)0},                                              \
            {(SCALAR)4, (SCALAR)20},                                             \
            {(SCALAR)8, (SCALAR)12}                                              \
        };                                                                       \
        const NODE_T original[] =                                                \
        {                                                                        \
            {(SCALAR)-2, (SCALAR)-6},                                            \
            {(SCALAR)0, (SCALAR)0},                                              \
            {(SCALAR)4, (SCALAR)20},                                             \
            {(SCALAR)8, (SCALAR)12}                                              \
        };                                                                       \
        SCALAR y = (SCALAR)42;                                                   \
                                                                                 \
        /* Exact endpoint/interior-knot values, distinct segment slopes. */      \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)-2, &y) == BBTC_STATUS_SUCCESS);                   \
        REQUIRE(y == (SCALAR)-6);                                                \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)0, &y) == BBTC_STATUS_SUCCESS);                    \
        REQUIRE(y == (SCALAR)0);                                                 \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)4, &y) == BBTC_STATUS_SUCCESS);                    \
        REQUIRE(y == (SCALAR)20);                                                \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)8, &y) == BBTC_STATUS_SUCCESS);                    \
        REQUIRE(y == (SCALAR)12);                                                \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)2, &y) == BBTC_STATUS_SUCCESS);                    \
        REQUIRE(y == (SCALAR)10);                                                \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)6, &y) == BBTC_STATUS_SUCCESS);                    \
        REQUIRE(y == (SCALAR)16);                                                \
        for (size_t i = 0; i < 4; ++i)                                           \
        {                                                                        \
            REQUIRE(nodes[i].x == original[i].x);                                \
            REQUIRE(nodes[i].y == original[i].y);                                \
        }                                                                        \
                                                                                 \
        /* Null and impossible extent take precedence even over NaN query. */    \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)0, NULL) == BBTC_STATUS_INVALID_ARGUMENT);         \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            NULL, 4, (SCALAR)0, &y) == BBTC_STATUS_INVALID_ARGUMENT);            \
        REQUIRE(y == (SCALAR)0 && !signbit(y));                                  \
        y = (SCALAR)42;                                                          \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 1, (SCALAR)NAN, &y) == BBTC_STATUS_INVALID_ARGUMENT);         \
        REQUIRE(y == (SCALAR)0 && !signbit(y));                                  \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, SIZE_MAX, (SCALAR)0, &y) == BBTC_STATUS_INVALID_ARGUMENT);    \
        REQUIRE(y == (SCALAR)0 && !signbit(y));                                  \
                                                                                 \
        /* Never clamp or extrapolate beyond either domain endpoint. */          \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)-3, &y) == BBTC_STATUS_OUTSIDE_DOMAIN);            \
        REQUIRE(y == (SCALAR)0 && !signbit(y));                                  \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)9, &y) == BBTC_STATUS_OUTSIDE_DOMAIN);             \
        REQUIRE(y == (SCALAR)0 && !signbit(y));                                  \
                                                                                 \
        /* Duplicates and inversions are never sorted or coalesced. */           \
        nodes[1].x = nodes[0].x;                                                 \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)2, &y) ==                                          \
            BBTC_STATUS_INCONSISTENT_CONFIGURATION);                             \
        REQUIRE(y == (SCALAR)0 && !signbit(y));                                  \
        nodes[1].x = (SCALAR)5;                                                  \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)2, &y) ==                                          \
            BBTC_STATUS_INCONSISTENT_CONFIGURATION);                             \
        nodes[1].x = (SCALAR)0;                                                  \
                                                                                 \
        /* A late NaN must beat an earlier infinity and ordering failure. */     \
        nodes[0].y = (SCALAR)INFINITY;                                           \
        nodes[2].x = (SCALAR)-1;                                                 \
        nodes[3].y = (SCALAR)NAN;                                                \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)INFINITY, &y) == BBTC_STATUS_NAN_INPUT);           \
        REQUIRE(y == (SCALAR)0 && !signbit(y));                                  \
        nodes[3].y = (SCALAR)12;                                                 \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)NAN, &y) == BBTC_STATUS_NAN_INPUT);                \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)0, &y) == BBTC_STATUS_NONFINITE_INPUT);            \
        REQUIRE(y == (SCALAR)0 && !signbit(y));                                  \
        nodes[0].y = (SCALAR)-6;                                                 \
        nodes[2].x = (SCALAR)4;                                                  \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)-INFINITY, &y) == BBTC_STATUS_NONFINITE_INPUT);    \
                                                                                 \
        /* Signed zero at exact nodes must survive without interpolation. */     \
        nodes[1].y = (SCALAR)-0.0;                                               \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            nodes, 4, (SCALAR)0, &y) == BBTC_STATUS_SUCCESS);                    \
        REQUIRE(y == (SCALAR)0 && signbit(y));                                   \
                                                                                 \
        /* Wide finite x span must succeed without setting FE_OVERFLOW. */      \
        const NODE_T wide_x[] =                                                 \
        {                                                                       \
            {-(BIG), (SCALAR)-10},                                              \
            { (BIG), (SCALAR)10}                                                \
        };                                                                      \
        const int check_x_flags = clear_fp_exceptions_if_supported();           \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                    \
            wide_x, 2, (SCALAR)0, &y) == BBTC_STATUS_SUCCESS);                  \
        REQUIRE(y == (SCALAR)0);                                                \
        if (check_x_flags)                                                      \
            REQUIRE(no_fp_overflow());                                          \
                                                                                \
        /* Opposite-sign ordinates also require a pre-subtraction guard. */     \
        const NODE_T wide_y[] =                                                 \
        {                                                                       \
            {(SCALAR)0, -(BIG)},                                                \
            {(SCALAR)2,  (BIG)}                                                 \
        };                                                                      \
        const int check_y_flags = clear_fp_exceptions_if_supported();           \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                    \
            wide_y, 2, (SCALAR)1, &y) == BBTC_STATUS_SUCCESS);                  \
        REQUIRE(y == (SCALAR)0);                                                \
        if (check_y_flags)                                                      \
            REQUIRE(no_fp_overflow());                                          \
                                                                                \
        /* Reverse the ordinate direction: +MAX to -MAX. */                     \
        const NODE_T reverse_y[] =                                              \
        {                                                                       \
            {(SCALAR)0,  (BIG)},                                                \
            {(SCALAR)2, -(BIG)}                                                 \
        };                                                                      \
        const int check_reverse_flags = clear_fp_exceptions_if_supported();     \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                    \
            reverse_y, 2, (SCALAR)1, &y) == BBTC_STATUS_SUCCESS);               \
        REQUIRE(y == (SCALAR)0);                                                \
        if (check_reverse_flags)                                                \
            REQUIRE(no_fp_overflow());                                          \
                                                                                \
        /* Closely spaced representable knots; never collapse to double. */      \
        const NODE_T fine[] =                                                    \
        {                                                                        \
            {(SCALAR)1, (SCALAR)0},                                              \
            {(SCALAR)1 + (SCALAR)4 * (EPS), (SCALAR)8}                           \
        };                                                                       \
        REQUIRE(bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
            fine, 2, (SCALAR)1 + (EPS), &y) == BBTC_STATUS_SUCCESS);             \
        REQUIRE(y == (SCALAR)2);                                                 \
        return 1;                                                                \
    }

DEFINE_LINEAR_TEST(float, float, bbtc_numeric_linear_node_float_t, FLT_MAX, FLT_EPSILON)
DEFINE_LINEAR_TEST(double, double, bbtc_numeric_linear_node_double_t, DBL_MAX, DBL_EPSILON)
DEFINE_LINEAR_TEST(
    long_double,
    long double,
    bbtc_numeric_linear_node_long_double_t,
    LDBL_MAX,
    LDBL_EPSILON
)

#undef DEFINE_LINEAR_TEST

int main(void)
{
    if (!test_float() || !test_double() || !test_long_double())
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
