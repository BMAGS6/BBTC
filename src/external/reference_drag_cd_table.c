/**
 * @file
 * @brief Drag-1b3b strict dimensionless Cd(Mach) adapter implementation.
 *
 * The reference-drag structural validator and generic interpolation kernel
 * have deliberately different responsibilities. This file composes them
 * without importing reference arrays, inventing physical conversions, or
 * weakening their separate, tested contracts.
 *
 * All tables are caller-owned. Never cast reference-drag node pointers to
 * numerics-node pointers: similar-looking structs are NOT interchangeable C
 * object types. Only the selected segment is copied to a typed stack pair.
 */

#include <bbtc/external_ballistics/reference_drag_cd_table.h>
#include <bbtc/numerics/linear_table.h>

#include <math.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Generate a complete adapter for a single native floating-point type.
 *
 * @details
 * The initial validation checks output and count before any element read.
 * The explicit quantity gate makes a historical G-function an unsupported
 * option, even if its numbers happen to resemble positive dimensionless Cd.
 * Validation of the *entire* table precedes searching: rejecting a malformed
 * unused node is intentional, not an optimization opportunity.
 *
 * The binary search maintains `0 <= lo < hi < count` and halves the bracket
 * until two adjacent records remain. Only their typed values are copied into
 * the generic kernel's different record representation. The kernel preserves
 * exact knots and uses the same native scalar family, never double as a
 * universal intermediate. The result is published only if positive/finite.
 *
 * A future validated-table object may avoid rescanning immutable records,
 * but must establish and document a sound lifetime/mutation invariant first.
 */
#define BBTC_DEFINE_CD_TABLE_EVALUATE(SUFFIX, SCALAR, DRAG_NODE, DRAG_SUMMARY, NUM_NODE) \
    bbtc_status_e                                                                    \
    bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(                               \
        const bbtc_eb_reference_drag_quantity_e quantity,                           \
        const DRAG_NODE* const nodes,                                                 \
        const size_t count,                                                           \
        const SCALAR mach,                                                            \
        SCALAR* const out_cd                                                          \
    )                                                                                \
    {                                                                                \
        if (out_cd == NULL)                                                          \
            return BBTC_STATUS_INVALID_ARGUMENT;                                     \
                                                                                     \
        *out_cd = (SCALAR)0;                                                         \
                                                                                     \
        if (nodes == NULL || count < 2 || count > PTRDIFF_MAX / sizeof(*nodes))       \
            return BBTC_STATUS_INVALID_ARGUMENT;                                     \
                                                                                     \
        if (quantity != BBTC_EB_REFERENCE_DRAG_QUANTITY_CD)                           \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                          \
                                                                                     \
        if (isnan(mach))                                                              \
            return BBTC_STATUS_NAN_INPUT;                                            \
                                                                                     \
        DRAG_SUMMARY summary = {0};                                                  \
        const bbtc_status_e validity =                                               \
            bbtc_eb_reference_drag_table_validate_##SUFFIX(                          \
                nodes, count, &summary);                                             \
        if (validity != BBTC_STATUS_SUCCESS)                                         \
            return validity;                                                         \
                                                                                     \
        if (isinf(mach))                                                              \
            return BBTC_STATUS_NONFINITE_INPUT;                                      \
                                                                                     \
        if (mach < summary.mach_min || mach > summary.mach_max)                       \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                       \
                                                                                     \
        size_t lo = 0;                                                               \
        size_t hi = count - 1;                                                        \
                                                                                     \
        while (hi - lo > 1)                                                          \
        {                                                                            \
            const size_t mid = lo + (hi - lo) / 2;                                   \
                                                                                     \
            if (mach < nodes[mid].mach)                                               \
                hi = mid;                                                            \
            else                                                                     \
                lo = mid;                                                            \
        }                                                                            \
                                                                                     \
        /* Explicit value-copy: no layout assumption or strict-aliasing cast. */     \
        const NUM_NODE segment[2] =                                                   \
        {                                                                            \
            {nodes[lo].mach, nodes[lo].ordinate},                                    \
            {nodes[hi].mach, nodes[hi].ordinate}                                     \
        };                                                                           \
                                                                                     \
        SCALAR evaluated = (SCALAR)0;                                                 \
        const bbtc_status_e result =                                                  \
            bbtc_numeric_linear_table_evaluate_##SUFFIX(                             \
                segment, 2, mach, &evaluated);                                        \
        if (result != BBTC_STATUS_SUCCESS)                                            \
            return result;                                                           \
                                                                                     \
        /* A positive Cd table must not yield zero/negative/NaN/Inf Cd. */            \
        if (!isfinite(evaluated) || evaluated <= (SCALAR)0)                           \
            return BBTC_STATUS_NUMERICAL_FAILURE;                                    \
                                                                                     \
        *out_cd = evaluated;                                                          \
        return BBTC_STATUS_SUCCESS;                                                   \
    }

BBTC_DEFINE_CD_TABLE_EVALUATE(
    float,
    float,
    bbtc_eb_reference_drag_node_float_t,
    bbtc_eb_reference_drag_summary_float_t,
    bbtc_numeric_linear_node_float_t
)

BBTC_DEFINE_CD_TABLE_EVALUATE(
    double,
    double,
    bbtc_eb_reference_drag_node_double_t,
    bbtc_eb_reference_drag_summary_double_t,
    bbtc_numeric_linear_node_double_t
)

BBTC_DEFINE_CD_TABLE_EVALUATE(
    long_double,
    long double,
    bbtc_eb_reference_drag_node_long_double_t,
    bbtc_eb_reference_drag_summary_long_double_t,
    bbtc_numeric_linear_node_long_double_t
)

#undef BBTC_DEFINE_CD_TABLE_EVALUATE
