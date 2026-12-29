/**
 * @file reference_drag_catalog.c
 * @brief Drag-1a immutable historical-model registry and structural checks.
 *
 * Catalog rows record provenance, audit findings, and the availability /
 * qualification state of each historical reference identity.
 *
 * After Drag-1b3c, the nine Cd/Mach models (G1, G2, G5, G6, G7, G8, GI,
 * GS, RA4) report `built_in_available = true` and `qualification =
 * QUALIFIED`. Their immutable coefficient arrays are exposed through
 * reference_drag_builtin.h, and the runtime evaluation is delegated to
 * the checked Drag-1b3b adapter. See that module and
 * DRAG_1B3C_BUILTIN_REFERENCE_DATA.md for the exact meaning of
 * "qualified".
 *
 * GL remains unavailable and UNQUALIFIED. GL comes from a historical
 * velocity-indexed G-function rather than a dimensionless Cd/Mach
 * representation. The historic GL.csv contains an inconsistent duplicate
 * Mach 1.155219 (ordinates 0.1663 and 0.2033) and two order inversions.
 * Never treat it as a valid Cd/Mach table or coerce it into the Cd group.
 *
 * The upstream links originate from JBM Ballistics' download archive;
 * the old BBTC `main` files were individually scanned during the Drag-1a
 * audit. Licensing is by project decision, not legal determination; see
 * the design doc.
 */

#include <bbtc/external_ballistics/reference_drag_catalog.h>

#include <stddef.h>
#include <stdint.h>
#include <math.h>

/**
 * @brief Static immutable candidates, indexed by a controlled switch below.
 *
 * Each row supplies an audit trail, not an implicit source of runtime data.
 * The boolean is deliberately false and qualification deliberately unqualified
 * for every row until separate scientific acceptance work occurs.
 */
/**
 * @brief Compile one candidate row with all production gates closed.
 *
 * This keeps the legacy file name tied to the public identity by construction;
 * the upstream source and audit bounds are explicit at each call site.
 */
#define BBTC_REFERENCE_DRAG_CANDIDATE(NAME, ROWS, MIN, MAX, KIND, QUAL, AVAIL, URL) \
    {                                                                          \
        .candidate_source_url = URL,                                           \
        .legacy_csv_path      = "CSV_Files/" #NAME ".csv",                     \
        .name                 = #NAME,                                         \
        .legacy_record_count  = ROWS,                                          \
        .legacy_mach_min      = MIN,                                           \
        .legacy_mach_max      = MAX,                                           \
        .model                = BBTC_EB_REFERENCE_DRAG_##NAME,                 \
        .quantity             = KIND,                                          \
        .qualification        = QUAL,                                          \
        .built_in_available   = AVAIL                                          \
    }

static const bbtc_eb_reference_drag_catalog_entry_t bbtc_reference_drag_candidates[] =
{
    /* Drag-1b3c: nine Cd/Mach models now ship as qualified immutable
     * built-in datasets via reference_drag_builtin.h. GL below remains
     * unavailable and unqualified: it is a velocity-indexed G-function,
     * not a Cd(Mach) table. */
    BBTC_REFERENCE_DRAG_CANDIDATE(G1, 79, 0.0, 5.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/mcg1.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(G2, 85, 0.0, 5.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/mcg2.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(G5, 76, 0.0, 5.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/mcg5.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(G6, 79, 0.0, 5.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/mcg6.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(G7, 84, 0.0, 5.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/mcg7.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(G8, 78, 0.0, 5.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/mcg8.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(GI, 81, 0.0, 5.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/mcgi.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(GL, 33, 0.355452, 3.199067,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_HISTORICAL_G,
        BBTC_EB_REFERENCE_DRAG_UNQUALIFIED, false,
        "https://jbmballistics.com/downloads/olin.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(GS, 81, 0.0, 4.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/mcgs.txt"),
    BBTC_REFERENCE_DRAG_CANDIDATE(RA4, 87, 0.0, 4.0,
        BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
        BBTC_EB_REFERENCE_DRAG_QUALIFIED, true,
        "https://jbmballistics.com/downloads/ra4.txt")
};

#undef BBTC_REFERENCE_DRAG_CANDIDATE

static_assert(
    sizeof(bbtc_reference_drag_candidates) / sizeof(bbtc_reference_drag_candidates[0]) == 10
);


bbtc_status_e
bbtc_eb_reference_drag_catalog_get(const bbtc_eb_reference_drag_model_e model,
                                   bbtc_eb_reference_drag_catalog_entry_t* const out_entry)
{
    if (out_entry == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_entry = (bbtc_eb_reference_drag_catalog_entry_t){0};

    /* A switch prevents arbitrary enum casts from indexing outside storage. */
    size_t index;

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

    *out_entry = bbtc_reference_drag_candidates[index];
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Declare one independent native-scalar structural validator.
 *
 * The three-pass scan gives NaN absolute priority over infinity and then
 * checks domain constraints and strict ordering. No coefficient evaluation is
 * performed and the input array is never sorted or modified. Typed access to
 * `mach` and `ordinate` preserves each family's original representation.
 */
#define BBTC_DEFINE_REFERENCE_DRAG_VALIDATE(SUFFIX, NODE_T, SUMMARY_T)          \
    bbtc_status_e                                                               \
    bbtc_eb_reference_drag_table_validate_##SUFFIX(                             \
        const NODE_T* const nodes,                                              \
        const size_t count,                                                     \
        SUMMARY_T* const out_summary                                            \
    )                                                                           \
    {                                                                           \
        if (out_summary == NULL)                                                \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        *out_summary = (SUMMARY_T){0};                                          \
                                                                                \
        if (nodes == NULL || count < 2 || count > PTRDIFF_MAX / sizeof(*nodes)) \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        for (size_t i = 0; i < count; ++i)                                      \
        {                                                                       \
            if (isnan(nodes[i].mach) || isnan(nodes[i].ordinate))               \
                return BBTC_STATUS_NAN_INPUT;                                   \
        }                                                                       \
                                                                                \
        for (size_t i = 0; i < count; ++i)                                      \
        {                                                                       \
            if (isinf(nodes[i].mach) || isinf(nodes[i].ordinate))               \
                return BBTC_STATUS_NONFINITE_INPUT;                             \
        }                                                                       \
                                                                                \
        for (size_t i = 0; i < count; ++i)                                      \
        {                                                                       \
            if (nodes[i].mach < 0 || nodes[i].ordinate <= 0)                    \
                return BBTC_STATUS_OUTSIDE_DOMAIN;                              \
        }                                                                       \
                                                                                \
        for (size_t i = 1; i < count; ++i)                                      \
        {                                                                       \
            if (nodes[i].mach <= nodes[i - 1].mach)                             \
                return BBTC_STATUS_INCONSISTENT_CONFIGURATION;                  \
        }                                                                       \
                                                                                \
        *out_summary = (SUMMARY_T){                                             \
            .count    = count,                                                     \
            .mach_min = nodes[0].mach,                                          \
            .mach_max = nodes[count - 1].mach                                   \
        };                                                                      \
                                                                                \
        return BBTC_STATUS_SUCCESS;                                             \
    }

BBTC_DEFINE_REFERENCE_DRAG_VALIDATE(
    float,
    bbtc_eb_reference_drag_node_float_t,
    bbtc_eb_reference_drag_summary_float_t
)

BBTC_DEFINE_REFERENCE_DRAG_VALIDATE(
    double,
    bbtc_eb_reference_drag_node_double_t,
    bbtc_eb_reference_drag_summary_double_t
)

BBTC_DEFINE_REFERENCE_DRAG_VALIDATE(
    long_double,
    bbtc_eb_reference_drag_node_long_double_t,
    bbtc_eb_reference_drag_summary_long_double_t
)

#undef BBTC_DEFINE_REFERENCE_DRAG_VALIDATE
