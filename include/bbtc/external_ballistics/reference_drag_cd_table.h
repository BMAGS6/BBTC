/**
 * @file
 * @brief Drag-1b3b: checked caller-supplied dimensionless Cd(Mach) adapter.
 *
 * The adapter connects the existing strict native-scalar reference-table
 * validator to the independent unit-agnostic linear interpolation kernel.
 * It does NOT manufacture reference datasets, certify their physical meaning,
 * convert ballistic coefficients, or register/enable built-in drag models.
 *
 * The quantity argument is an explicit caller assertion, not evidence of
 * provenance. Historical G-functions (including GL) are NOT Cd(Mach) curves.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_CD_TABLE_H
#define BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_CD_TABLE_H 1

#include <bbtc/external_ballistics/reference_drag_catalog.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Interpolate a checked, caller-owned native-float Cd-versus-Mach table.
 *
 * @details
 * The caller asserts `quantity == BBTC_EB_REFERENCE_DRAG_QUANTITY_CD`, meaning
 * that node ordinates are dimensionless drag coefficients and node abscissae
 * are dimensionless Mach numbers. Other quantity tags, including historical
 * velocity-indexed G-functions, are rejected. This is a metadata guard, NOT
 * validation that the caller's asserted physical meaning is truthful.
 *
 * All nodes must have finite, nonnegative, strictly increasing Mach and finite
 * positive Cd. At least two records are required. The query must be finite,
 * nonnegative and inside the table's closed Mach domain. The operation never
 * clamps, extrapolates, sorts, smooths, resamples, allocates, or performs I/O.
 *
 * It validates the complete borrowed table before a binary search, copies the
 * bracketing two nodes into an *independent typed* numeric pair, and delegates
 * the arithmetic to `bbtc_numeric_linear_table_evaluate_float`. In particular,
 * it never reinterprets the drag-node memory as a numerics-node type (which
 * could violate strict aliasing and layout guarantees). Exact input knot hits
 * retain the stored ordinate. The interpolated result must remain finite and
 * strictly positive; otherwise an arithmetic failure is returned.
 *
 * Output is transactional: if nonnull, `*out_cd` is set to positive zero
 * before validation, and remains positive zero on every error. No mutable
 * global state or persistent input pointers are used. Calls are reentrant
 * while callers keep each table immutable. `nodes` must identify at least
 * `count` actual objects and must not alias the output; invalid backing
 * storage and concurrent modification cannot be detected.
 *
 * @par Validation and status precedence
 * 1. Missing output/table or invalid count/extent: INVALID_ARGUMENT.
 * 2. Unsupported physical quantity assertion: UNSUPPORTED_MODEL_OR_OPTION.
 * 3. NaN query: NAN_INPUT.
 * 4. Complete table validation using the established Drag-1a precedence:
 *    table NaN, infinity, nonnegative-Mach/positive-Cd domain, then ordering.
 * 5. Infinite query: NONFINITE_INPUT.
 * 6. Finite query outside closed Mach interval: OUTSIDE_DOMAIN.
 * 7. Arithmetic error or invalid computed Cd: NUMERICAL_FAILURE.
 *
 * In particular, table-validation errors outrank an infinite query, but a
 * NaN query outranks invalid table contents. This ordering is intentional and
 * covered by tests; it is NOT identical to the generic numerical API's full
 * combined-array precedence.
 *
 * @par Performance and qualification
 * Every call is O(count) for whole-table validation plus O(log(count)) for
 * searching. This is a correctness-first adapter, not a cached fast path.
 * No data are shipped or scientifically qualified by this API. A matching
 * catalog identity, a passing source checksum, and a caller's Cd assertion
 * do NOT release any built-in reference drag model for production use.
 *
 * @param quantity Must assert dimensionless CD, never HISTORICAL_G or UNKNOWN.
 * @param nodes Borrowed native-float Mach/Cd records in strictly rising Mach.
 * @param count Number of valid array records, at least two.
 * @param mach Finite dimensionless Mach query in the closed input domain.
 * @param[out] out_cd Required native-float dimensionless Cd result.
 *
 * @retval BBTC_STATUS_SUCCESS Valid finite positive Cd result.
 * @retval BBTC_STATUS_INVALID_ARGUMENT Invalid storage or count/extent.
 * @retval BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION Unsupported quantity tag.
 * @retval BBTC_STATUS_NAN_INPUT NaN query or table coordinate.
 * @retval BBTC_STATUS_NONFINITE_INPUT Infinite query or table coordinate.
 * @retval BBTC_STATUS_OUTSIDE_DOMAIN Invalid table domain or query domain.
 * @retval BBTC_STATUS_INCONSISTENT_CONFIGURATION Nonascending Mach nodes.
 * @retval BBTC_STATUS_NUMERICAL_FAILURE Interpolation could not yield Cd > 0.
 */
bbtc_status_e
bbtc_eb_reference_drag_cd_table_evaluate_float(
    bbtc_eb_reference_drag_quantity_e quantity,
    const bbtc_eb_reference_drag_node_float_t* nodes,
    size_t count,
    float mach,
    float* out_cd
);

/**
 * @brief Native-double Cd(Mach) interpolation with the same contract.
 *
 * All metadata, domain, lifetime, precedence, performance, and failure
 * guarantees of the native-float entry point apply without downconversion.
 *
 * @param quantity Explicit assertion that ordinates represent Cd.
 * @param nodes Borrowed native-double Mach/Cd nodes.
 * @param count Number of available nodes.
 * @param mach Dimensionless native-double query.
 * @param[out] out_cd Native-double Cd or positive zero on error.
 * @return One of the statuses specified by the native-float contract.
 */
bbtc_status_e
bbtc_eb_reference_drag_cd_table_evaluate_double(
    bbtc_eb_reference_drag_quantity_e quantity,
    const bbtc_eb_reference_drag_node_double_t* nodes,
    size_t count,
    double mach,
    double* out_cd
);

/**
 * @brief Native-long-double Cd(Mach) interpolation with the same contract.
 *
 * All arithmetic and stored values stay native long double. The function
 * does not cast through double or infer the meaning of an upstream source.
 *
 * @param quantity Explicit assertion that ordinates represent Cd.
 * @param nodes Borrowed native-long-double Mach/Cd nodes.
 * @param count Number of available nodes.
 * @param mach Dimensionless native-long-double query.
 * @param[out] out_cd Native-long-double Cd or positive zero on error.
 * @return One of the statuses specified by the native-float contract.
 */
bbtc_status_e
bbtc_eb_reference_drag_cd_table_evaluate_long_double(
    bbtc_eb_reference_drag_quantity_e quantity,
    const bbtc_eb_reference_drag_node_long_double_t* nodes,
    size_t count,
    long double mach,
    long double* out_cd
);

#ifdef __cplusplus
    } /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_CD_TABLE_H */
