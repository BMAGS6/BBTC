/**
 * @file reference_drag_builtin_internal.h
 * @brief Internal descriptors linking catalog identities to generated data.
 *
 * Not part of the public API. Only the library's own translation units
 * (reference_drag_builtin.c and reference_drag_builtin_data.c) include it.
 *
 * Each descriptor is a (nodes, count) pair for one model at one precision.
 * The descriptor arrays are indexed by catalog enum value. GL's slot is
 * {NULL, 0} at every precision — GL is a historical G-function, not a
 * Cd(Mach) table, and must never be treated as one.
 *
 * The data arrays themselves are static inside the generated TU; only the
 * descriptor arrays are externally visible here. This keeps the raw data
 * internal while letting the implementation file access it by model.
 */
#ifndef BBTC_REFERENCE_DRAG_BUILTIN_INTERNAL_H
#define BBTC_REFERENCE_DRAG_BUILTIN_INTERNAL_H 1

#include <bbtc/external_ballistics/reference_drag_catalog.h>

#include <stddef.h>

#if defined(__cplusplus)
#   error "reference_drag_builtin_internal.h is a C-only internal header"
#endif

/** @brief Borrowed (nodes, count) pair for one float model. */
typedef struct bbtc_reference_drag_builtin_descriptor_float_t
{
    const bbtc_eb_reference_drag_node_float_t* nodes;
    size_t count;
}
bbtc_reference_drag_builtin_descriptor_float_t;

/** @brief Borrowed (nodes, count) pair for one double model. */
typedef struct bbtc_reference_drag_builtin_descriptor_double_t
{
    const bbtc_eb_reference_drag_node_double_t* nodes;
    size_t count;
}
bbtc_reference_drag_builtin_descriptor_double_t;

/** @brief Borrowed (nodes, count) pair for one long-double model. */
typedef struct bbtc_reference_drag_builtin_descriptor_long_double_t
{
    const bbtc_eb_reference_drag_node_long_double_t* nodes;
    size_t count;
}
bbtc_reference_drag_builtin_descriptor_long_double_t;

/**
 * @brief Internal number of catalog identities.
 *
 * Must equal the number of enum values in
 * ::bbtc_eb_reference_drag_model_e. The enum has no COUNT sentinel, so
 * this constant is used only for internal array sizing.
 */
#define BBTC_REFERENCE_DRAG_BUILTIN_MODEL_COUNT 10

/**
 * @brief Compile-time check that the enum layout matches the descriptor size.
 *
 * The catalog enum documents "values are intentionally fixed" and has
 * values 0..9 with RA4 == 9. If that invariant ever changes, this
 * static_assert fires at compile time rather than allowing an out-of-
 * bounds descriptor access at runtime.
 */
static_assert(
    (int)BBTC_EB_REFERENCE_DRAG_RA4 ==
        BBTC_REFERENCE_DRAG_BUILTIN_MODEL_COUNT - 1,
    "catalog enum values and built-in descriptor count must agree");

/** @brief Float descriptors indexed by catalog enum value. */
extern const bbtc_reference_drag_builtin_descriptor_float_t
    bbtc_reference_drag_builtin_descriptors_float[
        BBTC_REFERENCE_DRAG_BUILTIN_MODEL_COUNT];

/** @brief Double descriptors indexed by catalog enum value. */
extern const bbtc_reference_drag_builtin_descriptor_double_t
    bbtc_reference_drag_builtin_descriptors_double[
        BBTC_REFERENCE_DRAG_BUILTIN_MODEL_COUNT];

/** @brief Long-double descriptors indexed by catalog enum value. */
extern const bbtc_reference_drag_builtin_descriptor_long_double_t
    bbtc_reference_drag_builtin_descriptors_long_double[
        BBTC_REFERENCE_DRAG_BUILTIN_MODEL_COUNT];

#endif /* BBTC_REFERENCE_DRAG_BUILTIN_INTERNAL_H */
