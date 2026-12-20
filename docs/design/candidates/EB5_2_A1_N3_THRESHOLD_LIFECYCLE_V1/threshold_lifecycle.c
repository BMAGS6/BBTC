/**
 * @file threshold_lifecycle.c
 * @brief Research-only, per-instance, transactionally initialized A1 layer thresholds.
 *
 * @details Source-model decisions: accepted A1-N2D D01/D02, with geometric
 * altitude z in metres and exact represented-native-input layer ownership.
 * A complete table is built in local storage and published to the caller only
 * after all six cutoffs and predecessor conditions have been checked by the
 * immutable A1-N3 integer reference. No global cache or precision demotion.
 *
 * This source is a qualification experiment; it is NOT a BBTC public API.
 * The sibling reference is included unchanged, renaming only its standalone
 * main function. The pattern is deliberately limited to research programs.
 */
#define main bbtc_a1_n3_exact_reference_original_main
#include "../EB5_2_A1_N3_PORTABILITY_REFERENCE_V1/portable_boundaries.c"
#undef main

#include <string.h>
#include <pthread.h>

#define A1_TEST_POINTS 2'048U
#define A1_THREADS 4U
#define A1_THREAD_POINTS 512U
#define A1_TABLE_READY UINT32_C(0xA131D001)

typedef enum a1_lifecycle_status_e
{
    A1_LIFECYCLE_OK = 0,
    A1_LIFECYCLE_INVALID_ARGUMENT = 1,
    A1_LIFECYCLE_UNSUPPORTED = 2,
    A1_LIFECYCLE_UNINITIALIZED = 3,
    A1_LIFECYCLE_OUTSIDE_DOMAIN = 4,
    A1_LIFECYCLE_INJECTED_FAILURE = 5
} a1_lifecycle_status_e;

/**
 * @brief Instantiated independently for all three native C floating families.
 *
 * @param INJECTED_STEP Test-only failure injection. Zero means no injection;
 *        1..6 forces a failure after producing the indicated local cutoff.
 *        The public production design must not expose this test parameter.
 */
#define DEFINE_LIFECYCLE(NAME, TYPE, NEXTAFTER_FN, HEX_FORMAT, MANT_BITS) \
typedef struct NAME##_a1_table_t \
{ \
    TYPE cutoff[LAYER_COUNT]; \
    uint32_t ready; \
} NAME##_a1_table_t; \
static a1_lifecycle_status_e NAME##_init(NAME##_a1_table_t* out, unsigned injected_step) \
{ \
    if (out == NULL) \
        return A1_LIFECYCLE_INVALID_ARGUMENT; \
    *out = (NAME##_a1_table_t){0}; \
    if (FLT_RADIX != 2 || (MANT_BITS) > (int)MAX_SIGNIFICAND_BITS || \
        fegetround() != FE_TONEAREST) \
        return A1_LIFECYCLE_UNSUPPORTED; \
    NAME##_a1_table_t local = {0}; \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        const uint32_t h = layer_geopotential_m[i]; \
        TYPE cutoff = ((TYPE)EARTH_RADIUS_M * (TYPE)h) / \
                      (TYPE)(EARTH_RADIUS_M - h); \
        unsigned adjustments = 0U; \
        int relation = NAME##_compare(cutoff, h); \
        if (relation == -2) \
            return A1_LIFECYCLE_UNSUPPORTED; \
        while (relation < 0) \
        { \
            cutoff = NEXTAFTER_FN(cutoff, (TYPE)INFINITY); \
            if (++adjustments > MAX_THRESHOLD_ADJUSTMENTS) \
                return A1_LIFECYCLE_UNSUPPORTED; \
            relation = NAME##_compare(cutoff, h); \
            if (relation == -2) \
                return A1_LIFECYCLE_UNSUPPORTED; \
        } \
        TYPE before = NEXTAFTER_FN(cutoff, -(TYPE)INFINITY); \
        relation = NAME##_compare(before, h); \
        if (relation == -2) \
            return A1_LIFECYCLE_UNSUPPORTED; \
        while (relation >= 0) \
        { \
            cutoff = before; \
            before = NEXTAFTER_FN(cutoff, -(TYPE)INFINITY); \
            if (++adjustments > MAX_THRESHOLD_ADJUSTMENTS) \
                return A1_LIFECYCLE_UNSUPPORTED; \
            relation = NAME##_compare(before, h); \
            if (relation == -2) \
                return A1_LIFECYCLE_UNSUPPORTED; \
        } \
        if (NAME##_compare(cutoff, h) < 0 || \
            NAME##_compare(before, h) != -1 || \
            (i > 0U && !(cutoff > local.cutoff[i - 1U]))) \
            return A1_LIFECYCLE_UNSUPPORTED; \
        local.cutoff[i] = cutoff; \
        if (injected_step == i + 1U) \
            return A1_LIFECYCLE_INJECTED_FAILURE; \
    } \
    local.ready = A1_TABLE_READY; \
    *out = local; \
    return A1_LIFECYCLE_OK; \
} \
static a1_lifecycle_status_e NAME##_classify( \
    const NAME##_a1_table_t* table, TYPE z, int* out_layer) \
{ \
    if (out_layer != NULL) \
        *out_layer = 0; \
    if (table == NULL || out_layer == NULL) \
        return A1_LIFECYCLE_INVALID_ARGUMENT; \
    if (table->ready != A1_TABLE_READY) \
        return A1_LIFECYCLE_UNINITIALIZED; \
    if (fegetround() != FE_TONEAREST) \
        return A1_LIFECYCLE_UNSUPPORTED; \
    if (!isfinite(z) || z < (TYPE)0.0 || z > (TYPE)86'000.0) \
        return A1_LIFECYCLE_OUTSIDE_DOMAIN; \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        if (z < table->cutoff[i]) \
        { \
            *out_layer = (int)i; \
            return A1_LIFECYCLE_OK; \
        } \
    } \
    *out_layer = (int)LAYER_COUNT; \
    return A1_LIFECYCLE_OK; \
} \
typedef struct NAME##_thread_data_t \
{ \
    const NAME##_a1_table_t* table; \
    unsigned thread_number; \
    int result; \
} NAME##_thread_data_t; \
static void* NAME##_thread_main(void* opaque) \
{ \
    NAME##_thread_data_t* data = opaque; \
    uint32_t state = UINT32_C(0xA1B35719) ^ data->thread_number; \
    for (unsigned i = 0U; i < A1_THREAD_POINTS; ++i) \
    { \
        state = state * UINT32_C(1'664'525) + UINT32_C(1'013'904'223); \
        const TYPE z = (TYPE)(state % UINT32_C(86'000'001)) / (TYPE)1'000; \
        int layer = -1; \
        const a1_lifecycle_status_e status = NAME##_classify(data->table, z, &layer); \
        if (status != A1_LIFECYCLE_OK || layer != NAME##_layer(z)) \
        { \
            data->result = 1; \
            return NULL; \
        } \
    } \
    data->result = 0; \
    return NULL; \
} \
static int NAME##_run(void) \
{ \
    NAME##_a1_table_t table = {0}; \
    if (NAME##_init(&table, 0U) != A1_LIFECYCLE_OK || table.ready != A1_TABLE_READY) \
        return 1; \
    if (NAME##_init(NULL, 0U) != A1_LIFECYCLE_INVALID_ARGUMENT) \
        return 2; \
    for (unsigned step = 1U; step <= LAYER_COUNT; ++step) \
    { \
        NAME##_a1_table_t broken = table; \
        if (NAME##_init(&broken, step) != A1_LIFECYCLE_INJECTED_FAILURE || \
            broken.ready != 0U) \
            return 3; \
        for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
        { \
            if (broken.cutoff[i] != (TYPE)0.0) \
                return 4; \
        } \
    } \
    NAME##_a1_table_t copy = {0}; \
    if (NAME##_init(&copy, 0U) != A1_LIFECYCLE_OK) \
        return 5; \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        if (table.cutoff[i] != copy.cutoff[i]) \
            return 6; \
        TYPE cases[5] = {0}; \
        cases[2] = table.cutoff[i]; \
        cases[1] = NEXTAFTER_FN(cases[2], -(TYPE)INFINITY); \
        cases[0] = NEXTAFTER_FN(cases[1], -(TYPE)INFINITY); \
        cases[3] = NEXTAFTER_FN(cases[2], (TYPE)INFINITY); \
        cases[4] = NEXTAFTER_FN(cases[3], (TYPE)INFINITY); \
        for (unsigned j = 0U; j < 5U; ++j) \
        { \
            int got = -1; \
            if (NAME##_classify(&table, cases[j], &got) != A1_LIFECYCLE_OK || \
                got != NAME##_layer(cases[j])) \
                return 7; \
        } \
        printf("CUTOFF,%s,%u," HEX_FORMAT "\n", #NAME, \
               layer_geopotential_m[i], table.cutoff[i]); \
    } \
    uint32_t state = UINT32_C(0x31415926); \
    for (unsigned i = 0U; i < A1_TEST_POINTS; ++i) \
    { \
        state = state * UINT32_C(1'664'525) + UINT32_C(1'013'904'223); \
        const TYPE z = (TYPE)(state % UINT32_C(86'000'001)) / (TYPE)1'000; \
        int layer = -1; \
        if (NAME##_classify(&table, z, &layer) != A1_LIFECYCLE_OK || \
            layer != NAME##_layer(z)) \
            return 8; \
    } \
    TYPE edge[] = {(TYPE)0.0, -(TYPE)0.0, (TYPE)10'000.0, (TYPE)80'000.0, \
                   (TYPE)86'000.0}; \
    for (unsigned i = 0U; i < sizeof edge / sizeof edge[0]; ++i) \
    { \
        int got = -1; \
        if (NAME##_classify(&table, edge[i], &got) != A1_LIFECYCLE_OK || \
            got != NAME##_layer(edge[i])) \
            return 9; \
    } \
    TYPE rejected[] = {-(TYPE)1.0, NEXTAFTER_FN((TYPE)86'000.0, \
                     (TYPE)INFINITY), (TYPE)INFINITY, -(TYPE)INFINITY, (TYPE)NAN}; \
    for (unsigned i = 0U; i < sizeof rejected / sizeof rejected[0]; ++i) \
    { \
        int got = -1; \
        if (NAME##_classify(&table, rejected[i], &got) != \
            A1_LIFECYCLE_OUTSIDE_DOMAIN || got != 0) \
            return 10; \
    } \
    int got = -1; \
    NAME##_a1_table_t empty = {0}; \
    if (NAME##_classify(&empty, (TYPE)0.0, &got) != \
        A1_LIFECYCLE_UNINITIALIZED || got != 0) \
        return 11; \
    if (NAME##_classify(NULL, (TYPE)0.0, &got) != \
        A1_LIFECYCLE_INVALID_ARGUMENT || got != 0) \
        return 12; \
    if (NAME##_classify(&table, (TYPE)0.0, NULL) != \
        A1_LIFECYCLE_INVALID_ARGUMENT) \
        return 13; \
    pthread_t threads[A1_THREADS] = {0}; \
    NAME##_thread_data_t tasks[A1_THREADS] = {0}; \
    for (unsigned t = 0U; t < A1_THREADS; ++t) \
    { \
        tasks[t].table = &table; \
        tasks[t].thread_number = t + 1U; \
        if (pthread_create(&threads[t], NULL, NAME##_thread_main, &tasks[t]) != 0) \
            return 14; \
    } \
    for (unsigned t = 0U; t < A1_THREADS; ++t) \
    { \
        if (pthread_join(threads[t], NULL) != 0 || tasks[t].result != 0) \
            return 15; \
    } \
    printf("PASS,%s,%d,%zu,%u,%u,%u\n", #NAME, (MANT_BITS), sizeof(TYPE), \
           LAYER_COUNT, A1_TEST_POINTS, A1_THREADS); \
    return 0; \
}

DEFINE_LIFECYCLE(float, float, nextafterf, "%a", FLT_MANT_DIG)
DEFINE_LIFECYCLE(double, double, nextafter, "%a", DBL_MANT_DIG)
DEFINE_LIFECYCLE(long_double, long double, nextafterl, "%La", LDBL_MANT_DIG)

int main(void)
{
    if (FLT_RADIX != 2 || fegetround() != FE_TONEAREST ||
        FLT_MANT_DIG > (int)MAX_SIGNIFICAND_BITS ||
        DBL_MANT_DIG > (int)MAX_SIGNIFICAND_BITS ||
        LDBL_MANT_DIG > (int)MAX_SIGNIFICAND_BITS)
    {
        fputs("UNSUPPORTED: radix 2, FE_TONEAREST and <=192-bit significands required\n", stderr);
        return EXIT_FAILURE;
    }

    if (float_run() != 0 || double_run() != 0 || long_double_run() != 0)
    {
        fputs("FAIL: per-instance threshold lifecycle or classification\n", stderr);
        return EXIT_FAILURE;
    }

    /* Deliberately reject initialization and evaluation under a wrong fenv.
     * Rounding-mode manipulation is process-local in this single test thread.
     * Other threads are joined before the mode is altered. */
    if (fesetround(FE_UPWARD) != 0)
    {
        fputs("SKIP: environment cannot set FE_UPWARD\n", stderr);
        return EXIT_FAILURE;
    }

    float_a1_table_t rejected_table = {0};
    if (float_init(&rejected_table, 0U) != A1_LIFECYCLE_UNSUPPORTED ||
        rejected_table.ready != 0U)
    {
        fputs("FAIL: non-nearest initialization was not rejected\n", stderr);
        return EXIT_FAILURE;
    }

    float_a1_table_t valid_table = {0};
    if (fesetround(FE_TONEAREST) != 0 ||
        float_init(&valid_table, 0U) != A1_LIFECYCLE_OK ||
        fesetround(FE_UPWARD) != 0)
    {
        fputs("FAIL: cannot prepare rounding-mode evaluation test\n", stderr);
        return EXIT_FAILURE;
    }

    int layer = -1;
    if (float_classify(&valid_table, 12'000.0f, &layer) !=
        A1_LIFECYCLE_UNSUPPORTED || layer != 0 ||
        fesetround(FE_TONEAREST) != 0)
    {
        fputs("FAIL: non-nearest evaluation was not rejected\n", stderr);
        return EXIT_FAILURE;
    }

    puts("PASS,fenv,non-nearest initialization and evaluation rejected");
    puts("NOTE,research-only; unsupported ABIs and whole-evaluator libm accuracy unqualified");
    return EXIT_SUCCESS;
}
