/**
 * @file reference_drag_builtin.h
 * @brief Drag-1b3c: immutable, attributed built-in reference drag datasets.
 *
 * This module exposes the nine historical Cd(Mach) reference drag tables
 * that were authenticated in Drag-1a, numerically compared in Drag-1b0,
 * and are now embedded as immutable, compile-time-validated datasets.
 *
 * A separate "view" family returns a borrowed pointer to the raw nodes. A
 * separate "evaluate" family delegates to the checked Drag-1b3b adapter.
 *
 * The historical GL function is NOT exposed here. GL is a velocity-indexed
 * G-function, not a Cd(Mach) curve. Any call selecting GL is rejected.
 *
 * @par What "qualified" means in this module
 *
 * The catalog sets `qualification = BBTC_EB_REFERENCE_DRAG_QUALIFIED` and
 * `built_in_available = true` for these nine models. In BBTC terms, that
 * means only:
 *
 *   - Source bytes are authenticated (Drag-1a Git blob SHA, Drag-1b0
 *     upstream SHA-256, Drag-1b3a preflight).
 *   - Numerically identical to the published JBM Ballistics files, row
 *     for row, at the published decimal precision.
 *   - Structurally valid under the Drag-1a validator (finite, nonnegative
 *     Mach, strictly positive Cd, strict Mach monotonicity).
 *   - The author's project decision to proceed with these historical
 *     numerical data under a working public-domain/unrestricted-use
 *     assumption based on U.S. government provenance and JBM's public-use
 *     statement.
 *
 * It does NOT mean:
 *
 *   - Independent physical-measurement validation.
 *   - Uncertainty quantification against a real projectile.
 *   - That linear interpolation is adequate near sharp drag transitions.
 *   - That a specific projectile's actual Cd matches any reference curve.
 *   - A completed legal determination about redistribution rights.
 *
 * These are source-historical reference curves, not measured properties of
 * any particular firearm or projectile.
 *
 * @par Precision handling
 *
 * Each precision family (float, double, long double) receives its own
 * array parsed from the exact source decimal text. The compiler parses
 * each source literal independently into that precision's nearest
 * representation. No precision is derived from another by casting. In
 * particular, the long double arrays preserve as much of the source
 * decimal value as long double can represent, and are NOT silently
 * widened from double.
 *
 * @par Lifetime, ownership, and thread safety
 *
 * View and evaluate functions return or consume process-lifetime
 * immutable storage. Nodes returned by view must NOT be freed or modified.
 * There is no allocation, no I/O, no persistent borrowed state, and no
 * mutable global. Calls are reentrant while the returned arrays remain
 * immutable, which they always are.
 *
 * @par Performance
 *
 * The view functions are O(1). The evaluate functions are O(count) for
 * table validation plus O(log count) for segment lookup (inherited from
 * Drag-1b3b). No caching is performed. See Drag-1b3b for the rationale.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_BUILTIN_H
#define BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_BUILTIN_H 1

#include <bbtc/external_ballistics/reference_drag_catalog.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Borrow the built-in native-float Cd(Mach) table for one model.
 *
 * @details
 * On success, `*out_nodes` points to a static immutable array of at least
 * two nodes in strictly increasing Mach order, and `*out_count` is its
 * exact record count. The returned storage is process-lifetime; the caller
 * must NOT free or modify it.
 *
 * Only models whose catalog `built_in_available` flag is true can be
 * viewed. GL reports `built_in_available == false` and is therefore
 * rejected here. `qualification` is NOT checked by view: viewing raw
 * data does not imply it is qualified for a production evaluation.
 *
 * Transactional output: on any error, `*out_nodes` is set to NULL and
 * `*out_count` to zero. Both output pointers must be nonnull.
 *
 * @par Status precedence
 * 1. Null output pointer: INVALID_ARGUMENT.
 * 2. Unknown model enum value: UNSUPPORTED_MODEL_OR_OPTION (from catalog).
 * 3. `built_in_available == false`: UNSUPPORTED_MODEL_OR_OPTION.
 * 4. Internal descriptor invariant failure: INCONSISTENT_CONFIGURATION
 *    (defensive; never expected in a correctly built library).
 *
 * @param model Historical reference-model identity.
 * @param[out] out_nodes Borrowed node pointer; must be nonnull.
 * @param[out] out_count Borrowed node count; must be nonnull.
 *
 * @retval BBTC_STATUS_SUCCESS Borrowed view published.
 * @retval BBTC_STATUS_INVALID_ARGUMENT A required output pointer is null.
 * @retval BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION Model is unknown or not
 *         available as a built-in dataset.
 * @retval BBTC_STATUS_INCONSISTENT_CONFIGURATION Internal invariant failure.
 */
bbtc_status_e
bbtc_eb_reference_drag_builtin_view_float(
    bbtc_eb_reference_drag_model_e model,
    const bbtc_eb_reference_drag_node_float_t** out_nodes,
    size_t* out_count);

/**
 * @brief Native-double counterpart of
 *        ::bbtc_eb_reference_drag_builtin_view_float.
 *
 * All contract, precedence, ownership, and lifetime guarantees are identical.
 *
 * @param model Historical reference-model identity.
 * @param[out] out_nodes Borrowed node pointer; must be nonnull.
 * @param[out] out_count Borrowed node count; must be nonnull.
 * @return The documented native-float view status family.
 */
bbtc_status_e
bbtc_eb_reference_drag_builtin_view_double(
    bbtc_eb_reference_drag_model_e model,
    const bbtc_eb_reference_drag_node_double_t** out_nodes,
    size_t* out_count);

/**
 * @brief Native-long-double counterpart of
 *        ::bbtc_eb_reference_drag_builtin_view_float.
 *
 * All contract, precedence, ownership, and lifetime guarantees are identical.
 * The returned array is NOT a widened double array; it is a long-double
 * array parsed directly from the source decimal text.
 *
 * @param model Historical reference-model identity.
 * @param[out] out_nodes Borrowed node pointer; must be nonnull.
 * @param[out] out_count Borrowed node count; must be nonnull.
 * @return The documented native-float view status family.
 */
bbtc_status_e
bbtc_eb_reference_drag_builtin_view_long_double(
    bbtc_eb_reference_drag_model_e model,
    const bbtc_eb_reference_drag_node_long_double_t** out_nodes,
    size_t* out_count);

/**
 * @brief Evaluate the built-in native-float Cd for a qualified model.
 *
 * @details
 * The model must be both `built_in_available` and `qualified`. GL fails
 * both checks. On success, `*out_cd` is a finite strictly positive
 * dimensionless drag coefficient at the requested Mach.
 *
 * The evaluation itself is delegated to
 * ::bbtc_eb_reference_drag_cd_table_evaluate_float with
 * `quantity = BBTC_EB_REFERENCE_DRAG_QUANTITY_CD` and the model's full
 * built-in node array. Drag-1b3b's complete contract therefore applies:
 * no extrapolation, no clamping, whole-table validation, transactional
 * output, and the documented adapter error precedence.
 *
 * Transactional output: on any error, `*out_cd` is set to positive zero.
 *
 * @par Status precedence
 * 1. Null output: INVALID_ARGUMENT.
 * 2. Unknown model enum: UNSUPPORTED_MODEL_OR_OPTION.
 * 3. `built_in_available == false` (GL): UNSUPPORTED_MODEL_OR_OPTION.
 * 4. `qualification != QUALIFIED`: UNSUPPORTED_MODEL_OR_OPTION.
 * 5. Internal descriptor invariant failure: INCONSISTENT_CONFIGURATION.
 * 6. Remaining statuses: exactly as documented for
 *    ::bbtc_eb_reference_drag_cd_table_evaluate_float (NAN_INPUT,
 *    NONFINITE_INPUT, OUTSIDE_DOMAIN, NUMERICAL_FAILURE).
 *
 * @param model Historical reference-model identity.
 * @param mach Finite dimensionless Mach query inside the model's domain.
 * @param[out] out_cd Required native-float Cd result; must be nonnull.
 * @return Adapter status family with the extra built-in gates above.
 */
bbtc_status_e
bbtc_eb_reference_drag_builtin_evaluate_float(
    bbtc_eb_reference_drag_model_e model,
    float mach,
    float* out_cd);

/**
 * @brief Native-double counterpart of
 *        ::bbtc_eb_reference_drag_builtin_evaluate_float.
 *
 * All contract, precedence, ownership, and precision guarantees are
 * identical. No conversion through any other precision occurs.
 *
 * @param model Historical reference-model identity.
 * @param mach Finite native-double Mach query.
 * @param[out] out_cd Required native-double Cd result; must be nonnull.
 * @return The documented native-float evaluate status family.
 */
bbtc_status_e
bbtc_eb_reference_drag_builtin_evaluate_double(
    bbtc_eb_reference_drag_model_e model,
    double mach,
    double* out_cd);

/**
 * @brief Native-long-double counterpart of
 *        ::bbtc_eb_reference_drag_builtin_evaluate_float.
 *
 * All contract, precedence, ownership, and precision guarantees are
 * identical. No conversion through double occurs at any stage.
 *
 * @param model Historical reference-model identity.
 * @param mach Finite native-long-double Mach query.
 * @param[out] out_cd Required native-long-double Cd result; must be nonnull.
 * @return The documented native-float evaluate status family.
 */
bbtc_status_e
bbtc_eb_reference_drag_builtin_evaluate_long_double(
    bbtc_eb_reference_drag_model_e model,
    long double mach,
    long double* out_cd);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_BUILTIN_H */
