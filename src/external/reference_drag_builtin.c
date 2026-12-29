/**
 * @file reference_drag_builtin.c
 * @brief Drag-1b3c built-in reference drag implementation.
 *
 * Composes three existing pieces of infrastructure:
 *
 *   1. The Drag-1a catalog, for model identity validation and the
 *      built_in_available / qualification gates.
 *   2. The generated internal descriptors, for the raw immutable data.
 *   3. The Drag-1b3b adapter, for Cd(Mach) evaluation.
 *
 * There is no second interpolation path here. Every evaluate call ends in
 * ::bbtc_eb_reference_drag_cd_table_evaluate_<family>, so 1b3b's entire
 * contract — precedence, transactional output, no-extrapolation, whole-
 * table validation, native-precision arithmetic — applies unchanged.
 *
 * The model-to-index mapping is centralized in ::model_to_index. The
 * catalog uses the same pattern (a switch, not a direct cast index) so
 * an arbitrary out-of-range enum value cannot index past storage.
 */

#include <bbtc/external_ballistics/reference_drag_builtin.h>
#include <bbtc/external_ballistics/reference_drag_cd_table.h>

#include "reference_drag_builtin_internal.h"

#include <stddef.h>

/**
 * @brief Map a catalog model enum to its descriptor array index.
 *
 * Uses an explicit switch, matching the catalog implementation pattern.
 * Unknown values (including arbitrary uint8_t casts) are rejected rather
 * than used as an index into the descriptor arrays.
 *
 * @param model Caller-supplied model identity.
 * @param[out] out_index Descriptor array index on success.
 * @return BBTC_STATUS_SUCCESS, or UNSUPPORTED_MODEL_OR_OPTION for an
 *         unknown model enum value.
 */
static bbtc_status_e
model_to_index(const bbtc_eb_reference_drag_model_e model,
               size_t* const out_index)
{
    size_t index = 0;

    switch (model)
    {
        case BBTC_EB_REFERENCE_DRAG_G1:  index = 0; break;
        case BBTC_EB_REFERENCE_DRAG_G2:  index = 1; break;
        case BBTC_EB_REFERENCE_DRAG_G5:  index = 2; break;
        case BBTC_EB_REFERENCE_DRAG_G6:  index = 3; break;
        case BBTC_EB_REFERENCE_DRAG_G7:  index = 4; break;
        case BBTC_EB_REFERENCE_DRAG_G8:  index = 5; break;
        case BBTC_EB_REFERENCE_DRAG_GI:  index = 6; break;
        case BBTC_EB_REFERENCE_DRAG_GL:  index = 7; break;
        case BBTC_EB_REFERENCE_DRAG_GS:  index = 8; break;
        case BBTC_EB_REFERENCE_DRAG_RA4: index = 9; break;
        default:
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
    }

    *out_index = index;
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Generate one native-family view function.
 *
 * Order of checks is chosen so that a null output is reported before any
 * library state is consulted, and so that model validity is established
 * via the catalog (single source of truth) before the internal descriptor
 * is accessed. The internal invariant check
 *
 *     desc.nodes == NULL || desc.count < 2
 *
 * is defensive: a correctly generated library can never trip it. If it
 * ever fires, the build is internally inconsistent and the caller must
 * not proceed — hence INCONSISTENT_CONFIGURATION rather than a silent
 * null view with success.
 */
#define BBTC_DEFINE_BUILTIN_VIEW(SUFFIX, NODE, DESCRIPTOR)                    \
    bbtc_status_e                                                             \
    bbtc_eb_reference_drag_builtin_view_##SUFFIX(                             \
        const bbtc_eb_reference_drag_model_e model,                           \
        const NODE** const out_nodes,                                         \
        size_t* const out_count)                                              \
    {                                                                         \
        if (out_nodes == NULL || out_count == NULL)                           \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
                                                                              \
        *out_nodes = NULL;                                                    \
        *out_count = 0;                                                       \
                                                                              \
        bbtc_eb_reference_drag_catalog_entry_t entry;                         \
        const bbtc_status_e catalog_status =                                  \
            bbtc_eb_reference_drag_catalog_get(model, &entry);                \
        if (catalog_status != BBTC_STATUS_SUCCESS)                            \
            return catalog_status;                                            \
                                                                              \
        if (!entry.built_in_available)                                        \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                   \
                                                                              \
        size_t index = 0;                                                     \
        const bbtc_status_e index_status = model_to_index(model, &index);     \
        if (index_status != BBTC_STATUS_SUCCESS)                              \
            return index_status;                                              \
                                                                              \
        const DESCRIPTOR desc =                                               \
            bbtc_reference_drag_builtin_descriptors_##SUFFIX[index];          \
                                                                              \
        if (desc.nodes == NULL || desc.count < 2)                             \
            return BBTC_STATUS_INCONSISTENT_CONFIGURATION;                    \
                                                                              \
        *out_nodes = desc.nodes;                                              \
        *out_count = desc.count;                                              \
        return BBTC_STATUS_SUCCESS;                                           \
    }

BBTC_DEFINE_BUILTIN_VIEW(
    float,
    bbtc_eb_reference_drag_node_float_t,
    bbtc_reference_drag_builtin_descriptor_float_t)

BBTC_DEFINE_BUILTIN_VIEW(
    double,
    bbtc_eb_reference_drag_node_double_t,
    bbtc_reference_drag_builtin_descriptor_double_t)

BBTC_DEFINE_BUILTIN_VIEW(
    long_double,
    bbtc_eb_reference_drag_node_long_double_t,
    bbtc_reference_drag_builtin_descriptor_long_double_t)

#undef BBTC_DEFINE_BUILTIN_VIEW


/**
 * @brief Generate one native-family evaluate function.
 *
 * The evaluate gate is stricter than view: BOTH built_in_available and
 * qualification must hold. The adapter is then called with an explicit
 * Cd quantity assertion and the model's full node array. All query
 * validation, table validation, domain checks, and numeric failure
 * handling are the adapter's responsibility; we only add the model-level
 * gates on top.
 *
 * The transactional output guarantee is preserved: *out_cd is set to
 * positive zero before any other action, and is not written again until
 * the adapter itself publishes a successful result.
 */
#define BBTC_DEFINE_BUILTIN_EVALUATE(SUFFIX, SCALAR, DESCRIPTOR)              \
    bbtc_status_e                                                             \
    bbtc_eb_reference_drag_builtin_evaluate_##SUFFIX(                         \
        const bbtc_eb_reference_drag_model_e model,                           \
        const SCALAR mach,                                                    \
        SCALAR* const out_cd)                                                 \
    {                                                                         \
        if (out_cd == NULL)                                                   \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
                                                                              \
        *out_cd = (SCALAR)0;                                                  \
                                                                              \
        bbtc_eb_reference_drag_catalog_entry_t entry;                         \
        const bbtc_status_e catalog_status =                                  \
            bbtc_eb_reference_drag_catalog_get(model, &entry);                \
        if (catalog_status != BBTC_STATUS_SUCCESS)                            \
            return catalog_status;                                            \
                                                                              \
        if (!entry.built_in_available)                                        \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                   \
                                                                              \
        if (entry.qualification != BBTC_EB_REFERENCE_DRAG_QUALIFIED)          \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                   \
                                                                              \
        size_t index = 0;                                                     \
        const bbtc_status_e index_status = model_to_index(model, &index);     \
        if (index_status != BBTC_STATUS_SUCCESS)                              \
            return index_status;                                              \
                                                                              \
        const DESCRIPTOR desc =                                               \
            bbtc_reference_drag_builtin_descriptors_##SUFFIX[index];          \
                                                                              \
        if (desc.nodes == NULL || desc.count < 2)                             \
            return BBTC_STATUS_INCONSISTENT_CONFIGURATION;                    \
                                                                              \
        return bbtc_eb_reference_drag_cd_table_evaluate_##SUFFIX(             \
            BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,                               \
            desc.nodes,                                                       \
            desc.count,                                                       \
            mach,                                                             \
            out_cd);                                                          \
    }

BBTC_DEFINE_BUILTIN_EVALUATE(
    float,
    float,
    bbtc_reference_drag_builtin_descriptor_float_t)

BBTC_DEFINE_BUILTIN_EVALUATE(
    double,
    double,
    bbtc_reference_drag_builtin_descriptor_double_t)

BBTC_DEFINE_BUILTIN_EVALUATE(
    long_double,
    long double,
    bbtc_reference_drag_builtin_descriptor_long_double_t)

#undef BBTC_DEFINE_BUILTIN_EVALUATE
