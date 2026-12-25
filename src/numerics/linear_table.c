/**
 * @file
 * @brief Three independent scalar-family implementations of checked linear interpolation.
 *
 * This is a NUMERICAL utility, not a drag law. It does not read the legacy
 * CSVs, assume Mach numbers or return aerodynamic coefficients. All data are
 * caller-owned and checked before any arithmetic interpolation takes place.
 *
 * The implementation macro generates separately typed float/double/long
 * double functions. Every expression stays in the chosen native scalar type;
 * no common double representation or generic pointer casts are introduced.
 *
 * Operation outline:
 *   1. Transactionally zero the output and validate the entire table.
 *   2. Reject all non-increasing knots and out-of-domain finite requests.
 *   3. Binary-search the enclosing adjacent knots.
 *   4. Return exact knots unchanged; otherwise evaluate the linear segment.
 *
 * The exceptional span paths are deliberately local to the interpolator:
 * validation must not reject perfectly representable, wide-spaced knots just
 * because an intermediate subtraction overflows a scalar's exponent range.
 */

#include <bbtc/numerics/linear_table.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Constrain Clang optimizer transformations to honor FP status flags.
 *
 * Without explicit FENV_ACCESS, speculative or reassociated operations in
 * an optimized function can raise FE_OVERFLOW even when the source algorithm
 * selects its safe convex-combination path. This compiler-scoped directive
 * keeps the source-level prechecks meaningful under Clang's FP optimizer.
 * It does not claim blanket support for trapping FP exception environments.
 */
#if defined(__clang__)
#   pragma STDC FENV_ACCESS ON
#endif

/**
 * @brief Declare a complete, native-type-specific checked evaluator.
 *
 * A finite x1 - x0 or y1 - y0 can overflow when endpoints have opposite
 * signs. Evaluate a precondition BEFORE attempting either subtraction:
 * for x0 < 0 < x1, x1 >= MAX_FINITE + x0 is a conservative indication
 * that the x-span may overflow. MAX_FINITE + x0 itself cannot overflow,
 * because x0 is negative and both terms are finite. Reverse the endpoint
 * signs for a decreasing ordinate and apply the analogous predicate.
 *
 * When an x-span could overflow, construct the interpolation fraction from
 * half-scaled coordinates. This path is restricted to very wide intervals;
 * an interval with neighboring subnormal coordinates remains unscaled.
 *
 * If the ordinate difference could overflow, instead interpolate using the
 * convex combination (1 - t) * y0 + t * y1. Otherwise use a native fused
 * multiply-add to reduce rounding for ordinary linear segments.
 *
 * Using >= rather than > in the conservative guard may select the scaled
 * path near the largest finite span; that is deliberate. This avoids the
 * otherwise spurious FE_OVERFLOW flag (and an avoidable floating-point trap)
 * for supported wide-interval cases without changing the mathematical
 * interpolation convention or silently rejecting valid finite endpoints.
 * This does NOT qualify arbitrary rounding modes, traps, or other fenv flags.
 *
 * The caller owns nodes and must not modify them during evaluation; output
 * is written only after a finite result has been obtained.
 */
#define BBTC_DEFINE_LINEAR_EVALUATE(                                            \
    SUFFIX, SCALAR, NODE_T, FMA_FN, MAX_FINITE                                  \
)                                                                               \
    bbtc_status_e                                                               \
    bbtc_numeric_linear_table_evaluate_##SUFFIX(                                \
        const NODE_T* const nodes,                                              \
        const size_t count,                                                     \
        const SCALAR x,                                                         \
        SCALAR* const out_y                                                     \
    )                                                                           \
    {                                                                           \
        if (out_y == NULL)                                                      \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        *out_y = (SCALAR)0;                                                     \
                                                                                \
        if (nodes == NULL || count < 2 || count > PTRDIFF_MAX / sizeof(*nodes)) \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        /* Scan all NaNs before any infinity: precedence is independent of      \
         * record order and query position.                                  */ \
        if (isnan(x))                                                           \
            return BBTC_STATUS_NAN_INPUT;                                       \
                                                                                \
        for (size_t i = 0; i < count; ++i)                                      \
        {                                                                       \
            if (isnan(nodes[i].x) || isnan(nodes[i].y))                         \
                return BBTC_STATUS_NAN_INPUT;                                   \
        }                                                                       \
                                                                                \
        if (isinf(x))                                                           \
            return BBTC_STATUS_NONFINITE_INPUT;                                 \
                                                                                \
        for (size_t i = 0; i < count; ++i)                                      \
        {                                                                       \
            if (isinf(nodes[i].x) || isinf(nodes[i].y))                         \
                return BBTC_STATUS_NONFINITE_INPUT;                             \
        }                                                                       \
                                                                                \
        for (size_t i = 1; i < count; ++i)                                      \
        {                                                                       \
            if (nodes[i].x <= nodes[i - 1].x)                                   \
                return BBTC_STATUS_INCONSISTENT_CONFIGURATION;                  \
        }                                                                       \
                                                                                \
        if (x < nodes[0].x || x > nodes[count - 1].x)                           \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                  \
                                                                                \
        size_t lo = 0;                                                          \
        size_t hi = count - 1;                                                  \
                                                                                \
        /* hi-lo always shrinks; no index is formed outside [0, count). */      \
        while (hi - lo > 1)                                                     \
        {                                                                       \
            const size_t mid = lo + (hi - lo) / 2;                              \
                                                                                \
            if (x < nodes[mid].x)                                               \
                hi = mid;                                                       \
            else                                                                \
                lo = mid;                                                       \
        }                                                                       \
                                                                                \
        /* Preserve exact endpoint or interior-knot values, including -0. */    \
        if (x == nodes[lo].x)                                                   \
        {                                                                       \
            *out_y = nodes[lo].y;                                               \
            return BBTC_STATUS_SUCCESS;                                         \
        }                                                                       \
                                                                                \
        if (x == nodes[hi].x)                                                   \
        {                                                                       \
            *out_y = nodes[hi].y;                                               \
            return BBTC_STATUS_SUCCESS;                                         \
        }                                                                       \
                                                                                \
        const SCALAR x0 = nodes[lo].x;                                          \
        const SCALAR x1 = nodes[hi].x;                                          \
        SCALAR t;                                                               \
                                                                                \
        /* x1 - x0 may overflow although both endpoints are finite. */          \
        if (x0 < (SCALAR)0 && x1 > (SCALAR)0                                    \
            && x1 >= (MAX_FINITE) + x0)                                         \
        {                                                                       \
            const SCALAR half = (SCALAR)0.5;                                    \
            t = ((x * half) - (x0 * half))                                      \
                / ((x1 * half) - (x0 * half));                                  \
        }                                                                       \
        else                                                                    \
        {                                                                       \
            const SCALAR span = x1 - x0;                                        \
            t = (x - x0) / span;                                                \
        }                                                                       \
                                                                                \
        if (!isfinite(t) || t < (SCALAR)0 || t > (SCALAR)1)                     \
            return BBTC_STATUS_NUMERICAL_FAILURE;                               \
                                                                                \
        const SCALAR y0 = nodes[lo].y;                                          \
        const SCALAR y1 = nodes[hi].y;                                          \
        SCALAR interpolated_y;                                                  \
                                                                                \
        /* The signed y difference needs the same pre-subtraction guard. */     \
        if ((y0 < (SCALAR)0 && y1 > (SCALAR)0                                   \
             && y1 >= (MAX_FINITE) + y0)                                        \
         || (y1 < (SCALAR)0 && y0 > (SCALAR)0                                   \
             && y0 >= (MAX_FINITE) + y1))                                       \
        {                                                                       \
            interpolated_y = ((SCALAR)1 - t) * y0 + t * y1;                     \
        }                                                                       \
        else                                                                    \
        {                                                                       \
            const SCALAR delta_y = y1 - y0;                                     \
            interpolated_y = FMA_FN(t, delta_y, y0);                            \
        }                                                                       \
                                                                                \
        if (!isfinite(interpolated_y))                                          \
            return BBTC_STATUS_NUMERICAL_FAILURE;                               \
                                                                                \
        *out_y = interpolated_y;                                                \
        return BBTC_STATUS_SUCCESS;                                             \
    }

BBTC_DEFINE_LINEAR_EVALUATE(float, float, bbtc_numeric_linear_node_float_t, fmaf, FLT_MAX)
BBTC_DEFINE_LINEAR_EVALUATE(double, double, bbtc_numeric_linear_node_double_t, fma, DBL_MAX)
BBTC_DEFINE_LINEAR_EVALUATE(
    long_double,
    long double,
    bbtc_numeric_linear_node_long_double_t,
    fmal,
    LDBL_MAX
)

#undef BBTC_DEFINE_LINEAR_EVALUATE
