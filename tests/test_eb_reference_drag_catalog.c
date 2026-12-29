/**
 * @file
 * @brief Drag-1a recognition, fail-closed catalog, and three-family tests.
 *
 * No real projectile force, trajectory, or unqualified data are evaluated.
 */

#include <bbtc/external_ballistics/reference_drag_catalog.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>


/* Number of rows for each drag table */
#define DRAG_TABLE_G1_NUM_ROWS  79
#define DRAG_TABLE_G2_NUM_ROWS  85
#define DRAG_TABLE_G5_NUM_ROWS  76
#define DRAG_TABLE_G6_NUM_ROWS  79
#define DRAG_TABLE_G7_NUM_ROWS  84
#define DRAG_TABLE_G8_NUM_ROWS  78
#define DRAG_TABLE_GI_NUM_ROWS  81
#define DRAG_TABLE_GL_NUM_ROWS  33
#define DRAG_TABLE_GS_NUM_ROWS  81
#define DRAG_TABLE_RA4_NUM_ROWS 87

#define LEGACY_RECORD_INVALID_COUNT_SENTINEL 999

#define REQUIRE(expr)                                                         \
    do                                                                        \
    {                                                                         \
        if (!(expr))                                                          \
        {                                                                     \
            fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
            return 0;                                                         \
        }                                                                     \
    } while (0)


/**
 * @brief Confirm error outputs carry only exact nonnegative zeros/nulls.
 */
static int
catalog_entry_is_zero(const bbtc_eb_reference_drag_catalog_entry_t* const x)
{
    return x->candidate_source_url == NULL
        && x->legacy_csv_path      == NULL
        && x->name                 == NULL
        && x->legacy_record_count  == 0
        && x->legacy_mach_min      == 0.0
        && x->legacy_mach_max      == 0.0
        && x->model                == 0
        && x->quantity             == 0
        && x->qualification        == 0
        && !x->built_in_available
        && !signbit(x->legacy_mach_min)
        && !signbit(x->legacy_mach_max);
}


static int
test_catalog(void)
{
    static const char* const names[] =
    {
        "G1",
        "G2",
        "G5",
        "G6",
        "G7",
        "G8",
        "GI",
        "GL",
        "GS",
        "RA4"
    };

    static const size_t rows[] =
    {
        DRAG_TABLE_G1_NUM_ROWS,
        DRAG_TABLE_G2_NUM_ROWS,
        DRAG_TABLE_G5_NUM_ROWS,
        DRAG_TABLE_G6_NUM_ROWS,
        DRAG_TABLE_G7_NUM_ROWS,
        DRAG_TABLE_G8_NUM_ROWS,
        DRAG_TABLE_GI_NUM_ROWS,
        DRAG_TABLE_GL_NUM_ROWS,
        DRAG_TABLE_GS_NUM_ROWS,
        DRAG_TABLE_RA4_NUM_ROWS
    };

    for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); ++i)
    {
        bbtc_eb_reference_drag_catalog_entry_t entry = {0};
        entry.legacy_record_count = LEGACY_RECORD_INVALID_COUNT_SENTINEL;

        REQUIRE(bbtc_eb_reference_drag_catalog_get(
            (bbtc_eb_reference_drag_model_e)i, &entry) == BBTC_STATUS_SUCCESS);

        REQUIRE(strcmp(entry.name, names[i]) == 0);

        REQUIRE(entry.legacy_record_count == rows[i]);

        REQUIRE(entry.model == (bbtc_eb_reference_drag_model_e)i);

        REQUIRE(entry.candidate_source_url != NULL);

        REQUIRE(entry.legacy_csv_path != NULL);

        REQUIRE(entry.legacy_mach_min >= 0.0);

        REQUIRE(entry.legacy_mach_max > entry.legacy_mach_min);

        if (i == BBTC_EB_REFERENCE_DRAG_GL)
        {
            /*
             * GL remains excluded: it is a historical velocity-indexed
             * G-function, not a Cd(Mach) curve, and Drag-1b3c did not
             * qualify or make it available.
             */
            REQUIRE(entry.quantity == BBTC_EB_REFERENCE_DRAG_QUANTITY_HISTORICAL_G);
            REQUIRE(entry.qualification == BBTC_EB_REFERENCE_DRAG_UNQUALIFIED);
            REQUIRE(!entry.built_in_available);
            REQUIRE(entry.legacy_mach_min == 0.355452);
            REQUIRE(entry.legacy_mach_max == 3.199067);
        }

        else
        {
            /*
             * Drag-1b3c: the nine Cd/Mach models ship as immutable,
             * attributed, qualified built-in datasets. See
             * reference_drag_builtin.h for the precise meaning of
             * QUALIFIED.
             */
            REQUIRE(entry.quantity == BBTC_EB_REFERENCE_DRAG_QUANTITY_CD);
            REQUIRE(entry.qualification == BBTC_EB_REFERENCE_DRAG_QUALIFIED);
            REQUIRE(entry.built_in_available);
        }
    }

    REQUIRE(bbtc_eb_reference_drag_catalog_get(BBTC_EB_REFERENCE_DRAG_G1, NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);

    const unsigned int invalid_ids[] = {10, 128, 255};

    for (size_t i = 0; i < sizeof(invalid_ids) / sizeof(invalid_ids[0]); ++i)
    {
        bbtc_eb_reference_drag_catalog_entry_t entry = {0};

        entry.name                = "previous";
        entry.legacy_record_count = LEGACY_RECORD_INVALID_COUNT_SENTINEL;
        entry.built_in_available  = true;

        REQUIRE(bbtc_eb_reference_drag_catalog_get(
            (bbtc_eb_reference_drag_model_e)invalid_ids[i], &entry)
         == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);

        REQUIRE(catalog_entry_is_zero(&entry));
    }

    return 1;
}


/**
 * @brief Build independent validation tests for each native scalar family.
 *
 * Deliberately exercise status precedence using infinity in the first node and
 * NaN in the final node; a first-error scan would return the wrong status.
 */
#define DEFINE_TABLE_TEST(SUFFIX, NODE_T, SUMMARY_T, SCALAR, ONE, TWO)       \
    static int test_##SUFFIX(void)                                            \
    {                                                                        \
        NODE_T data[] =                                                      \
        {                                                                    \
            {(SCALAR)0, ONE},                                                \
            {ONE, TWO},                                                      \
            {TWO, ONE}                                                       \
        };                                                                   \
        SUMMARY_T result = {0};                                              \
        result.count = 99;                                                   \
        result.mach_min = ONE;                                               \
        result.mach_max = TWO;                                               \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, &result) == BBTC_STATUS_SUCCESS);                        \
        REQUIRE(result.count == 3);                                          \
        REQUIRE(result.mach_min == (SCALAR)0);                                \
        REQUIRE(result.mach_max == TWO);                                      \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, NULL) == BBTC_STATUS_INVALID_ARGUMENT);                 \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            NULL, 3, &result) == BBTC_STATUS_INVALID_ARGUMENT);              \
        REQUIRE(result.count == 0 && result.mach_min == 0                    \
                && result.mach_max == 0 && !signbit(result.mach_min)           \
                && !signbit(result.mach_max));                                \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 1, &result) == BBTC_STATUS_INVALID_ARGUMENT);              \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, SIZE_MAX, &result) == BBTC_STATUS_INVALID_ARGUMENT);        \
        data[1].mach = data[0].mach;                                         \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, &result) == BBTC_STATUS_INCONSISTENT_CONFIGURATION);     \
        REQUIRE(result.count == 0 && result.mach_min == 0                    \
                && result.mach_max == 0);                                     \
        data[1].mach = TWO + ONE;                                             \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, &result) == BBTC_STATUS_INCONSISTENT_CONFIGURATION);     \
        data[1].mach = ONE;                                                   \
        data[0].mach = -ONE;                                                  \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, &result) == BBTC_STATUS_OUTSIDE_DOMAIN);                 \
        data[0].mach = (SCALAR)0;                                             \
        data[1].ordinate = (SCALAR)0;                                         \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, &result) == BBTC_STATUS_OUTSIDE_DOMAIN);                 \
        data[1].ordinate = ONE;                                               \
        data[0].mach = (SCALAR)INFINITY;                                      \
        data[2].ordinate = (SCALAR)NAN;                                       \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, &result) == BBTC_STATUS_NAN_INPUT);                      \
        data[2].ordinate = TWO;                                               \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, &result) == BBTC_STATUS_NONFINITE_INPUT);                \
        data[0].mach = (SCALAR)0;                                             \
        data[2].ordinate = -ONE;                                              \
        REQUIRE(bbtc_eb_reference_drag_table_validate_##SUFFIX(             \
            data, 3, &result) == BBTC_STATUS_OUTSIDE_DOMAIN);                 \
        REQUIRE(result.count == 0 && result.mach_min == 0                    \
                && result.mach_max == 0 && !signbit(result.mach_min)           \
                && !signbit(result.mach_max));                                \
        return 1;                                                            \
    }

DEFINE_TABLE_TEST(
    float,
    bbtc_eb_reference_drag_node_float_t,
    bbtc_eb_reference_drag_summary_float_t,
    float,
    1.0f,
    2.0f
)

DEFINE_TABLE_TEST(
    double,
    bbtc_eb_reference_drag_node_double_t,
    bbtc_eb_reference_drag_summary_double_t,
    double,
    1.0,
    2.0
)

DEFINE_TABLE_TEST(
    long_double,
    bbtc_eb_reference_drag_node_long_double_t,
    bbtc_eb_reference_drag_summary_long_double_t,
    long double,
    1.0L,
    2.0L
)

#undef DEFINE_TABLE_TEST


static int
test_native_long_double_endpoint(void)
{
    /* Must not round through double when long double has greater precision. */
    if (LDBL_MANT_DIG > DBL_MANT_DIG)
    {
        const long double fine = 1.0L + LDBL_EPSILON;
        const bbtc_eb_reference_drag_node_long_double_t nodes[] =
        {
            {1.0L, 0.5L},
            {fine, 0.6L}
        };

        bbtc_eb_reference_drag_summary_long_double_t summary = {0};

        REQUIRE(bbtc_eb_reference_drag_table_validate_long_double(
            nodes, 2, &summary) == BBTC_STATUS_SUCCESS);

        REQUIRE(summary.mach_max == fine);

        REQUIRE(summary.mach_max > 1.0L);
    }

    return 1;
}


int main(void)
{
    if (!test_catalog()
     || !test_float()
     || !test_double()
     || !test_long_double()
     || !test_native_long_double_endpoint())
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
