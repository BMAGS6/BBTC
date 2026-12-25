/**
 * @file
 * @brief Drag-1b1 native-precision, unit-agnostic linear-table evaluator.
 *
 * The numeric kernel intentionally knows nothing about projectile geometry,
 * Mach number, atmospheric density, drag coefficients, historical G-functions,
 * ballistic coefficients, or provenance. A caller must establish the physical
 * meaning and consistent units of each axis before using these values.
 *
 * The same kernel can later interpolate a reviewed Cd(Mach) curve or a
 * separately reviewed velocity-indexed historical G-function. Sharing an
 * interpolation algorithm DOES NOT make those quantities interchangeable.
 *
 * This header introduces neither qualified built-in data nor a force model.
 */
#ifndef BBTC_NUMERICS_LINEAR_TABLE_H
#define BBTC_NUMERICS_LINEAR_TABLE_H 1

#include <bbtc/status.h>

#include <stddef.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief One native-float (abscissa, ordinate) pair in caller-owned storage.
 *
 * `x` and `y` may have arbitrary physical units chosen by the caller.
 * Ordinate values may be positive, zero, or negative; neither the library nor
 * this record interprets their meaning. Both values must be finite.
 */
typedef struct bbtc_numeric_linear_node_float_t
{
    float x;    /**< Independent variable; strictly increasing across nodes. */
    float y;    /**< Dependent variable; finite and otherwise unrestricted. */
}
bbtc_numeric_linear_node_float_t;

/** @brief Native-double counterpart of bbtc_numeric_linear_node_float_t. */
typedef struct bbtc_numeric_linear_node_double_t
{
    double x;   /**< Independent variable; strictly increasing across nodes. */
    double y;   /**< Dependent variable; finite and otherwise unrestricted. */
}
bbtc_numeric_linear_node_double_t;

/** @brief Native-long-double counterpart, with no conversion through double. */
typedef struct bbtc_numeric_linear_node_long_double_t
{
    long double x;  /**< Independent variable; strictly increasing across nodes. */
    long double y;  /**< Dependent variable; finite and otherwise unrestricted. */
}
bbtc_numeric_linear_node_long_double_t;

/**
 * @brief Interpolate a borrowed, native-float piecewise-linear table.
 *
 * @details
 * There must be at least two nodes in ascending *strict* x order. Every
 * coordinate must be finite. Evaluation is defined on the CLOSED interval
 * [nodes[0].x, nodes[count-1].x]. Interior nodes are continuous, with a
 * separate straight-line segment between each adjacent pair. Exact node hits
 * return that node's y verbatim, including the sign of a zero ordinate.
 * There is no clamping, extrapolation, sorting, merging, smoothing or implicit
 * resampling. The library never interprets axes as Mach, velocity or Cd.
 *
 * For adjacent nodes (x0,y0) and (x1,y1), the mathematical result is
 *
 *     t = (x-x0) / (x1-x0),    y = y0 + t*(y1-y0),    0 <= t <= 1.
 *
 * The implementation uses native arithmetic and fused multiply-add when
 * the ordinate difference is safely representable. Before subtracting
 * opposite-sign endpoints, it detects a potentially overflowing difference:
 * a very wide x span uses half-scaled coordinates, and a very wide y span
 * uses a convex weighted-endpoint form. The checks avoid unnecessary
 * intermediate FE_OVERFLOW for these cases; they do not promise exact
 * real arithmetic, support for floating-point traps, or cleared fenv flags.
 * Non-exact results are subject to the active floating-point environment,
 * rounding, underflow and implementation-defined extended precision.
 *
 * There is no allocation, I/O, hidden global state, mutation or retention of
 * the borrowed nodes. Concurrent calls are reentrant if the caller keeps the
 * table immutable throughout each call. Each evaluation checks every record
 * and therefore costs O(count) validation plus O(log(count)) lookup.
 *
 * @par Failure and validation precedence
 * 1. Null output, null table, count < 2, or count byte extent > PTRDIFF_MAX:
 *    BBTC_STATUS_INVALID_ARGUMENT.
 * 2. NaN query OR NaN anywhere in the table: BBTC_STATUS_NAN_INPUT.
 * 3. Infinite query OR infinite table value: BBTC_STATUS_NONFINITE_INPUT.
 * 4. Duplicate or decreasing x nodes: BBTC_STATUS_INCONSISTENT_CONFIGURATION.
 * 5. Finite query outside the closed x domain: BBTC_STATUS_OUTSIDE_DOMAIN.
 * 6. Nonfinite computed intermediate/output: BBTC_STATUS_NUMERICAL_FAILURE.
 *
 * A nonnull output is set to *positive* zero before validation; every error
 * leaves it at positive zero. Input/output objects must not overlap. Invalid
 * pointers and incorrect allocation lengths cannot be detected by the API:
 * caller must supply a real array of at least `count` nodes.
 *
 * @param nodes Borrowed, immutable contiguous node array.
 * @param count Number of valid nodes available in `nodes`.
 * @param x Finite requested abscissa, with the same units as nodes[].x.
 * @param[out] out_y Required output, in the units of nodes[].y.
 * @retval BBTC_STATUS_SUCCESS Finite interpolation/exact-node result.
 * @retval BBTC_STATUS_INVALID_ARGUMENT Invalid pointers or count.
 * @retval BBTC_STATUS_NAN_INPUT At least one input coordinate is NaN.
 * @retval BBTC_STATUS_NONFINITE_INPUT At least one input coordinate is infinite.
 * @retval BBTC_STATUS_INCONSISTENT_CONFIGURATION Non-increasing table x.
 * @retval BBTC_STATUS_OUTSIDE_DOMAIN Query outside the closed table domain.
 * @retval BBTC_STATUS_NUMERICAL_FAILURE Arithmetic could not yield finite y.
 */
bbtc_status_e
bbtc_numeric_linear_table_evaluate_float(
    const bbtc_numeric_linear_node_float_t* nodes,
    size_t count,
    float x,
    float* out_y
);

/**
 * @brief Native-double interpolation with the exact same input, domain,
 *        error-precedence, ownership and thread-safety contract as the
 *        native-float evaluator.
 *
 * @param nodes Borrowed, immutable double-precision node array.
 * @param count Available elements, at least two.
 * @param x Finite abscissa in the table's independent-variable units.
 * @param[out] out_y Native-double result or positive zero on any failure.
 * @return The documented native-float evaluator status family.
 */
bbtc_status_e
bbtc_numeric_linear_table_evaluate_double(
    const bbtc_numeric_linear_node_double_t* nodes,
    size_t count,
    double x,
    double* out_y
);

/**
 * @brief Native-long-double interpolation, without downcasting to double.
 *
 * All documented native-float requirements and failure statuses apply.
 * Platforms where long double has additional mantissa bits preserve those
 * bits in lookup, intermediate arithmetic, and the output.
 *
 * @param nodes Borrowed, immutable long-double node array.
 * @param count Available elements, at least two.
 * @param x Finite native-long-double abscissa.
 * @param[out] out_y Native-long-double result or positive zero on failure.
 * @return The documented native-float evaluator status family.
 */
bbtc_status_e
bbtc_numeric_linear_table_evaluate_long_double(
    const bbtc_numeric_linear_node_long_double_t* nodes,
    size_t count,
    long double x,
    long double* out_y
);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_NUMERICS_LINEAR_TABLE_H */
