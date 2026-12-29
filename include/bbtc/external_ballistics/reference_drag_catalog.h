/**
 * @file
 * @brief Drag-1a identities, source qualification, and structural table checks.
 *
 * This API deliberately does not evaluate drag, derive ballistic coefficients,
 * or adapt to EB3.5 force/moment providers. Recognizing a historical name is
 * not proof that source data are physically normalized, licensed, or usable.
 *
 * After Drag-1b3c, all ten identities are recognized and the nine
 * Cd/Mach models (G1, G2, G5, G6, G7, G8, GI, GS, RA4) ship as
 * immutable, attributed, qualified built-in datasets through
 * reference_drag_builtin.h. GL remains unavailable and UNQUALIFIED: it
 * is a historical velocity-indexed G-function, not a Cd(Mach) curve.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_CATALOG_H
#define BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_CATALOG_H 1

#include <bbtc/status.h>

#include <stddef.h>
#include <stdint.h>

#if defined(__STDC_VERSION__) && __STDC_VERSION__ < 202311L
#   include <stdbool.h>
#endif

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Historical reference-drag model identity; values are intentionally fixed.
 *
 * These values are not the legacy `DragModel` enum, and no integer conversion
 * between the two APIs is defined. Unknown values never select G1 implicitly.
 * The custom-table facility planned for Drag-1b is not a built-in model ID.
 */
typedef enum bbtc_eb_reference_drag_model : uint8_t
{
    BBTC_EB_REFERENCE_DRAG_G1  = 0,
    BBTC_EB_REFERENCE_DRAG_G2  = 1,
    BBTC_EB_REFERENCE_DRAG_G5  = 2,
    BBTC_EB_REFERENCE_DRAG_G6  = 3,
    BBTC_EB_REFERENCE_DRAG_G7  = 4,
    BBTC_EB_REFERENCE_DRAG_G8  = 5,
    BBTC_EB_REFERENCE_DRAG_GI  = 6,
    BBTC_EB_REFERENCE_DRAG_GL  = 7,
    BBTC_EB_REFERENCE_DRAG_GS  = 8,
    BBTC_EB_REFERENCE_DRAG_RA4 = 9
}
bbtc_eb_reference_drag_model_e;

/**
 * @brief Kind of quantity a *candidate* legacy dataset appears to tabulate.
 *
 * This is source-audit metadata, not an automatic unit conversion or an
 * assertion that a real projectile has the reference projectile's Cd.
 */
typedef enum bbtc_eb_reference_drag_quantity : uint8_t
{
    /** Cannot safely identify the physical ordinate or its normalization. */
    BBTC_EB_REFERENCE_DRAG_QUANTITY_UNKNOWN = 0,

    /** Candidate source states dimensionless Cd versus dimensionless Mach. */
    BBTC_EB_REFERENCE_DRAG_QUANTITY_CD = 1,

    /** Historic G-function values; never treat these as dimensionless Cd. */
    BBTC_EB_REFERENCE_DRAG_QUANTITY_HISTORICAL_G = 2
}
bbtc_eb_reference_drag_quantity_e;

/**
 * @brief Scientific qualification state of a built-in reference dataset.
 *
 * A structurally well-formed legacy file is not itself qualified. No dataset
 * has been imported or qualified by Drag-1a.
 */
typedef enum bbtc_eb_reference_drag_qualification : uint8_t
{
    BBTC_EB_REFERENCE_DRAG_UNQUALIFIED = 0,
    BBTC_EB_REFERENCE_DRAG_QUALIFIED   = 1
}
bbtc_eb_reference_drag_qualification_e;

/**
 * @brief Immutable catalog entry copied by value to the caller.
 *
 * @details
 * Text fields point to static, process-lifetime, null-terminated strings and
 * must not be freed or modified. The legacy path is relative to the *old*
 * BBTC `main` branch, not necessarily present in the rewrite. The source URL
 * is a candidate provenance lead; it does not certify licensing or exact
 * numerical agreement. Legacy bounds/count are descriptive audit findings,
 * not runtime interpolation boundaries and not accuracy guarantees.
 *
 * `built_in_available` is separate from `qualification`; BOTH must be
 * checked before a production evaluator can use a built-in table. As of
 * Drag-1b3c, the nine Cd/Mach models report built_in_available = true
 * and qualification = QUALIFIED. GL reports false / UNQUALIFIED. See
 * reference_drag_builtin.h for the exact meaning of "qualified".
 */
typedef struct bbtc_eb_reference_drag_catalog_entry_t
{
    /** Candidate upstream source; not a certification of rights or accuracy. */
    const char* candidate_source_url;

    /** Legacy branch dataset path, never an automatic runtime file lookup. */
    const char* legacy_csv_path;

    /** Stable human-readable reference-model name. */
    const char* name;

    /** Number of nonempty numeric lines found in the historic CSV. */
    size_t legacy_record_count;

    /** Smallest candidate legacy Mach value, dimensionless. */
    double legacy_mach_min;

    /** Largest candidate legacy Mach value, dimensionless. */
    double legacy_mach_max;

    /** Historical identity of the reference model. */
    bbtc_eb_reference_drag_model_e model;

    /** Provisional identification of the source ordinate. */
    bbtc_eb_reference_drag_quantity_e quantity;

    /** Scientific qualification of a runtime built-in dataset. */
    bbtc_eb_reference_drag_qualification_e qualification;

    /** False until an immutable, qualified runtime dataset is explicitly added. */
    bool built_in_available;
}
bbtc_eb_reference_drag_catalog_entry_t;

/**
 * @brief Query one recognized built-in identity without selecting a model.
 *
 * @param model Historical reference-model identity.
 * @param[out] out_entry Destination for a complete metadata copy.
 *
 * @retval BBTC_STATUS_SUCCESS Model is recognized (NOT necessarily available).
 * @retval BBTC_STATUS_INVALID_ARGUMENT `out_entry` is null.
 * @retval BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION Model identity is unknown.
 *
 * If `out_entry` is non-null it is completely zeroed before model validation
 * and remains zero on any error. There is no I/O, allocation, mutable global
 * model selection, or thread synchronization. Concurrent calls are reentrant.
 */
bbtc_status_e
bbtc_eb_reference_drag_catalog_get(bbtc_eb_reference_drag_model_e model,
                                   bbtc_eb_reference_drag_catalog_entry_t* out_entry);

/**
 * @brief One element of a borrowed native-float (Mach, ordinate) table.
 *
 * The ordinate's physical meaning must be supplied and validated separately.
 * Structural validation does not establish that it represents Cd.
 */
typedef struct bbtc_eb_reference_drag_node_float_t
{
    float mach;
    float ordinate;
}
bbtc_eb_reference_drag_node_float_t;

/** @brief One element of a native-double reference-drag table. */
typedef struct bbtc_eb_reference_drag_node_double_t
{
    double mach;
    double ordinate;
}
bbtc_eb_reference_drag_node_double_t;

/** @brief One element of a native-long-double reference-drag table. */
typedef struct bbtc_eb_reference_drag_node_long_double_t
{
    long double mach;
    long double ordinate;
}
bbtc_eb_reference_drag_node_long_double_t;

/** @brief Native-float domain summary of a structurally valid table. */
typedef struct bbtc_eb_reference_drag_summary_float_t
{
    size_t count;
    float mach_min;
    float mach_max;
} bbtc_eb_reference_drag_summary_float_t;

/** @brief Native-double domain summary of a structurally valid table. */
typedef struct bbtc_eb_reference_drag_summary_double_t
{
    size_t count;
    double mach_min;
    double mach_max;
} bbtc_eb_reference_drag_summary_double_t;

/** @brief Native-long-double domain summary of a structurally valid table. */
typedef struct bbtc_eb_reference_drag_summary_long_double_t
{
    size_t count;
    long double mach_min;
    long double mach_max;
} bbtc_eb_reference_drag_summary_long_double_t;

/**
 * @brief Validate a borrowed native-float tabulation without interpreting it.
 *
 * @details
 * Requires at least two nodes, each with finite Mach >= 0, finite ordinate
 * > 0, and strictly increasing Mach. Duplicates (even with equal ordinates)
 * and out-of-order records fail rather than being silently sorted or merged.
 * Nodes are read only and never retained or modified; the caller owns their
 * lifetime. The summary is a copy, not a view into the data.
 *
 * Validation precedence is: missing/invalid storage and count;
 * any NaN anywhere; any infinity anywhere; out-of-domain negative Mach or
 * nonpositive ordinate; finally non-increasing Mach. No interpolation,
 * extrapolation, units inference, or dataset certification is performed.
 *
 * Results are transactional: every failure with non-null `out_summary`
 * leaves it at exact positive zero. On success, domain endpoints are copied
 * from original native-float inputs, without conversion through `double`.
 *
 * `nodes` and `out_summary` must refer to nonoverlapping valid objects.
 * Callers must supply storage for `count` elements; this function cannot
 * detect an invalid pointer or an incorrect allocation length.
 *
 * @retval BBTC_STATUS_SUCCESS All structural invariants hold.
 * @retval BBTC_STATUS_INVALID_ARGUMENT A pointer is null, count < 2, or the
 *                                     byte extent exceeds PTRDIFF_MAX.
 * @retval BBTC_STATUS_NAN_INPUT At least one node contains NaN.
 * @retval BBTC_STATUS_NONFINITE_INPUT At least one node contains infinity.
 * @retval BBTC_STATUS_OUTSIDE_DOMAIN A Mach is negative or ordinate <= 0.
 * @retval BBTC_STATUS_INCONSISTENT_CONFIGURATION Mach nodes are not strict.
 */
bbtc_status_e
bbtc_eb_reference_drag_table_validate_float(
    const bbtc_eb_reference_drag_node_float_t* nodes,
    size_t count,
    bbtc_eb_reference_drag_summary_float_t* out_summary
);

/** @brief Native-double table validation with identical status precedence. */
bbtc_status_e
bbtc_eb_reference_drag_table_validate_double(
    const bbtc_eb_reference_drag_node_double_t* nodes,
    size_t count,
    bbtc_eb_reference_drag_summary_double_t* out_summary
);

/** @brief Native-long-double table validation with identical guarantees. */
bbtc_status_e
bbtc_eb_reference_drag_table_validate_long_double(
    const bbtc_eb_reference_drag_node_long_double_t* nodes,
    size_t count,
    bbtc_eb_reference_drag_summary_long_double_t* out_summary
);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_CATALOG_H */
