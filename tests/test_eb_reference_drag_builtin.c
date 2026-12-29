/**
 * @file test_eb_reference_drag_builtin.c
 * @brief Drag-1b3c built-in reference data regression tests.
 *
 * These tests verify the integration between the immutable built-in
 * datasets and the public API: catalog flags, view data, evaluate
 * correctness, GL exclusion, and transactional output.
 *
 * They use the real built-in data, not synthetic values. After the
 * generator has been run, a failure here indicates a genuine integration
 * bug. Before the generator has been run (data file still placeholder),
 * the tests will fail with INCONSISTENT_CONFIGURATION — that is the
 * intended signal to run the generator.
 *
 * The tests do NOT re-verify the source data against the JBM files.
 * That verification is the generator's responsibility; the Drag-1b0
 * source-comparison tests remain the primary evidence for numeric
 * identity with the published sources.
 */
#include <bbtc/external_ballistics/reference_drag_builtin.h>
#include <bbtc/external_ballistics/reference_drag_catalog.h>
#include <bbtc/external_ballistics/reference_drag_cd_table.h>

#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <math.h>

/** @brief Fail immediately with a precise file, line, and assertion string. */
#define REQUIRE(TEST)                                                       \
    do                                                                      \
    {                                                                       \
        if (!(TEST))                                                        \
        {                                                                   \
            fprintf(stderr, "%s:%d: check failed: %s\n",                    \
                    __FILE__, __LINE__, #TEST);                             \
            return 0;                                                       \
        }                                                                   \
    } while (0)

/**
 * @brief All nine Cd/Mach models with qualified built-in data.
 *
 * GL is deliberately absent. Its exclusion is tested separately below.
 */
static const bbtc_eb_reference_drag_model_e k_cd_models[] =
{
    BBTC_EB_REFERENCE_DRAG_G1,
    BBTC_EB_REFERENCE_DRAG_G2,
    BBTC_EB_REFERENCE_DRAG_G5,
    BBTC_EB_REFERENCE_DRAG_G6,
    BBTC_EB_REFERENCE_DRAG_G7,
    BBTC_EB_REFERENCE_DRAG_G8,
    BBTC_EB_REFERENCE_DRAG_GI,
    BBTC_EB_REFERENCE_DRAG_GS,
    BBTC_EB_REFERENCE_DRAG_RA4,
};

#define K_CD_MODEL_COUNT (sizeof(k_cd_models) / sizeof(k_cd_models[0]))


static int test_catalog_flags(void)
{
    for (size_t i = 0; i < K_CD_MODEL_COUNT; ++i)
    {
        bbtc_eb_reference_drag_catalog_entry_t entry = {0};
        REQUIRE(bbtc_eb_reference_drag_catalog_get(k_cd_models[i], &entry)
                == BBTC_STATUS_SUCCESS);
        REQUIRE(entry.built_in_available);
        REQUIRE(entry.qualification == BBTC_EB_REFERENCE_DRAG_QUALIFIED);
        REQUIRE(entry.quantity == BBTC_EB_REFERENCE_DRAG_QUANTITY_CD);
    }

    /* GL must remain unavailable, unqualified, and typed HISTORICAL_G. */
    bbtc_eb_reference_drag_catalog_entry_t gl = {0};
    REQUIRE(bbtc_eb_reference_drag_catalog_get(BBTC_EB_REFERENCE_DRAG_GL, &gl)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(!gl.built_in_available);
    REQUIRE(gl.qualification == BBTC_EB_REFERENCE_DRAG_UNQUALIFIED);
    REQUIRE(gl.quantity == BBTC_EB_REFERENCE_DRAG_QUANTITY_HISTORICAL_G);

    return 1;
}


static int test_view_matches_catalog(void)
{
    for (size_t i = 0; i < K_CD_MODEL_COUNT; ++i)
    {
        const bbtc_eb_reference_drag_model_e model = k_cd_models[i];

        bbtc_eb_reference_drag_catalog_entry_t entry = {0};
        REQUIRE(bbtc_eb_reference_drag_catalog_get(model, &entry)
                == BBTC_STATUS_SUCCESS);

        const bbtc_eb_reference_drag_node_double_t* nodes = NULL;
        size_t count = 0;
        REQUIRE(bbtc_eb_reference_drag_builtin_view_double(model, &nodes, &count)
                == BBTC_STATUS_SUCCESS);
        REQUIRE(nodes != NULL);
        REQUIRE(count == entry.legacy_record_count);
        REQUIRE(count >= 2);

        /* Endpoint Mach values must match the catalog's descriptive bounds. */
        REQUIRE(nodes[0].mach == entry.legacy_mach_min);
        REQUIRE(nodes[count - 1].mach == entry.legacy_mach_max);
    }

    return 1;
}


static int test_view_across_precisions(void)
{
    for (size_t i = 0; i < K_CD_MODEL_COUNT; ++i)
    {
        const bbtc_eb_reference_drag_model_e model = k_cd_models[i];

        const bbtc_eb_reference_drag_node_float_t* f_nodes = NULL;
        const bbtc_eb_reference_drag_node_double_t* d_nodes = NULL;
        const bbtc_eb_reference_drag_node_long_double_t* l_nodes = NULL;
        size_t f_count = 0, d_count = 0, l_count = 0;

        REQUIRE(bbtc_eb_reference_drag_builtin_view_float(model, &f_nodes, &f_count)
                == BBTC_STATUS_SUCCESS);
        REQUIRE(bbtc_eb_reference_drag_builtin_view_double(model, &d_nodes, &d_count)
                == BBTC_STATUS_SUCCESS);
        REQUIRE(bbtc_eb_reference_drag_builtin_view_long_double(model, &l_nodes, &l_count)
                == BBTC_STATUS_SUCCESS);

        REQUIRE(f_count == d_count);
        REQUIRE(d_count == l_count);
        REQUIRE(f_nodes != NULL);
        REQUIRE(d_nodes != NULL);
        REQUIRE(l_nodes != NULL);
    }

    return 1;
}


static int test_view_rejects_gl(void)
{
    /* Pass non-NULL/non-zero "before" values so we verify the transactional
     * reset, not just that the function did not touch the outputs. */
    bbtc_eb_reference_drag_node_double_t dummy = {0};
    const bbtc_eb_reference_drag_node_double_t* nodes = &dummy;
    size_t count = 42;

    const bbtc_status_e s = bbtc_eb_reference_drag_builtin_view_double(
        BBTC_EB_REFERENCE_DRAG_GL, &nodes, &count);

    REQUIRE(s == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
    REQUIRE(nodes == NULL);
    REQUIRE(count == 0);
    return 1;
}


static int test_view_rejects_unknown_enum(void)
{
    bbtc_eb_reference_drag_node_double_t dummy = {0};
    const bbtc_eb_reference_drag_node_double_t* nodes = &dummy;
    size_t count = 42;

    const bbtc_status_e s = bbtc_eb_reference_drag_builtin_view_double(
        (bbtc_eb_reference_drag_model_e)42, &nodes, &count);

    REQUIRE(s == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
    REQUIRE(nodes == NULL);
    REQUIRE(count == 0);
    return 1;
}


static int test_view_rejects_null_outputs(void)
{
    const bbtc_eb_reference_drag_node_double_t* nodes = NULL;
    size_t count = 0;

    REQUIRE(bbtc_eb_reference_drag_builtin_view_double(
        BBTC_EB_REFERENCE_DRAG_G1, NULL, &count)
        == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(bbtc_eb_reference_drag_builtin_view_double(
        BBTC_EB_REFERENCE_DRAG_G1, &nodes, NULL)
        == BBTC_STATUS_INVALID_ARGUMENT);

    return 1;
}


static int test_evaluate_matches_adapter(void)
{
    /*
     * The built-in evaluate is a thin gate over the 1b3b adapter. Verify
     * exact bitwise equality of results at representative query points.
     * This catches a regression where the built-in path might diverge
     * from the adapter (e.g. wrong segment, wrong count, wrong quantity).
     */
    for (size_t i = 0; i < K_CD_MODEL_COUNT; ++i)
    {
        const bbtc_eb_reference_drag_model_e model = k_cd_models[i];

        const bbtc_eb_reference_drag_node_double_t* nodes = NULL;
        size_t count = 0;
        REQUIRE(bbtc_eb_reference_drag_builtin_view_double(model, &nodes, &count)
                == BBTC_STATUS_SUCCESS);
        REQUIRE(count >= 2);

        const double first = nodes[0].mach;
        const double last = nodes[count - 1].mach;
        const double queries[] = {
            first,
            last,
            nodes[count / 2].mach,
            0.5 * (first + last),
            0.5 * (first + nodes[1].mach),
        };

        for (size_t q = 0; q < sizeof(queries) / sizeof(queries[0]); ++q)
        {
            double direct_result = -1.0;
            const bbtc_status_e direct_status =
                bbtc_eb_reference_drag_cd_table_evaluate_double(
                    BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
                    nodes, count, queries[q], &direct_result);
            REQUIRE(direct_status == BBTC_STATUS_SUCCESS);

            double builtin_result = -2.0;
            const bbtc_status_e builtin_status =
                bbtc_eb_reference_drag_builtin_evaluate_double(
                    model, queries[q], &builtin_result);
            REQUIRE(builtin_status == BBTC_STATUS_SUCCESS);

            /* Bitwise equality: both paths must reach the same code. */
            REQUIRE(builtin_result == direct_result);
        }
    }

    return 1;
}


static int test_evaluate_rejects_gl(void)
{
    double result = 42.0;
    const bbtc_status_e s = bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_GL, 1.0, &result);
    REQUIRE(s == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
    REQUIRE(result == 0.0 && !signbit(result));
    return 1;
}


static int test_evaluate_rejects_unknown_model(void)
{
    double result = 42.0;
    const bbtc_status_e s = bbtc_eb_reference_drag_builtin_evaluate_double(
        (bbtc_eb_reference_drag_model_e)99, 1.0, &result);
    REQUIRE(s == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
    REQUIRE(result == 0.0 && !signbit(result));
    return 1;
}


static int test_evaluate_rejects_null_output(void)
{
    const bbtc_status_e s = bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, 1.0, NULL);
    REQUIRE(s == BBTC_STATUS_INVALID_ARGUMENT);
    return 1;
}


static int test_evaluate_domain_bounds(void)
{
    /*
     * G1's domain is [0, 5]. Endpoints must succeed; values just outside
     * must fail with OUTSIDE_DOMAIN and leave output transactional.
     */
    double result = 99.0;
    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, -0.1, &result)
        == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(result == 0.0 && !signbit(result));

    result = 99.0;
    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, 5.1, &result)
        == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(result == 0.0 && !signbit(result));

    result = 99.0;
    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, 0.0, &result)
        == BBTC_STATUS_SUCCESS);
    REQUIRE(result > 0.0);

    result = 99.0;
    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, 5.0, &result)
        == BBTC_STATUS_SUCCESS);
    REQUIRE(result > 0.0);

    return 1;
}


static int test_evaluate_nan_query(void)
{
    double result = 99.0;
    const bbtc_status_e s = bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, NAN, &result);
    REQUIRE(s == BBTC_STATUS_NAN_INPUT);
    REQUIRE(result == 0.0 && !signbit(result));
    return 1;
}


static int test_evaluate_inf_query(void)
{
    double result = 99.0;
    const bbtc_status_e s = bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, INFINITY, &result);
    REQUIRE(s == BBTC_STATUS_NONFINITE_INPUT);
    REQUIRE(result == 0.0 && !signbit(result));
    return 1;
}


static int test_evaluate_all_precisions_link(void)
{
    /*
     * Smoke check that each native-family evaluate function links,
     * accepts a valid query, and produces a positive Cd. Values are not
     * compared across precisions — that would test the interpolator,
     * not this API.
     */
    float fr = 0.0f;
    double dr = 0.0;
    long double lr = 0.0L;

    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_float(
        BBTC_EB_REFERENCE_DRAG_G1, 1.0f, &fr) == BBTC_STATUS_SUCCESS);
    REQUIRE(fr > 0.0f);

    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, 1.0, &dr) == BBTC_STATUS_SUCCESS);
    REQUIRE(dr > 0.0);

    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_long_double(
        BBTC_EB_REFERENCE_DRAG_G1, 1.0L, &lr) == BBTC_STATUS_SUCCESS);
    REQUIRE(lr > 0.0L);

    return 1;
}


int main(void)
{
    if (!test_catalog_flags()) return EXIT_FAILURE;
    if (!test_view_matches_catalog()) return EXIT_FAILURE;
    if (!test_view_across_precisions()) return EXIT_FAILURE;
    if (!test_view_rejects_gl()) return EXIT_FAILURE;
    if (!test_view_rejects_unknown_enum()) return EXIT_FAILURE;
    if (!test_view_rejects_null_outputs()) return EXIT_FAILURE;
    if (!test_evaluate_matches_adapter()) return EXIT_FAILURE;
    if (!test_evaluate_rejects_gl()) return EXIT_FAILURE;
    if (!test_evaluate_rejects_unknown_model()) return EXIT_FAILURE;
    if (!test_evaluate_rejects_null_output()) return EXIT_FAILURE;
    if (!test_evaluate_domain_bounds()) return EXIT_FAILURE;
    if (!test_evaluate_nan_query()) return EXIT_FAILURE;
    if (!test_evaluate_inf_query()) return EXIT_FAILURE;
    if (!test_evaluate_all_precisions_link()) return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
