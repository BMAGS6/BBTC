/**
 * @file fastpath_benchmark.c
 * @brief Research-only fast threshold vs exact classifier benchmark.
 *
 * @details This test intentionally includes the already published A1-N3
 * reference translation unit, renamed only to keep its main out of this test.
 * All exact comparisons and decomposition code are REUSED UNCHANGED. No BBTC
 * production code or V3 research evaluator is modified.
 *
 * Fast-path thresholds are derived ONCE per type using exact comparisons and
 * nextafter, then tested against an exact independent classifier on a fixed
 * deterministic input set (including threshold neighbors). Timings are
 * host-specific research observations; they are not contract guarantees.
 */
#define _POSIX_C_SOURCE 200809L
#define main bbtc_a1_n3_reference_original_main
#include "../EB5_2_A1_N3_PORTABILITY_REFERENCE_V1/portable_boundaries.c"
#undef main

#include <string.h>
#include <time.h>

#ifndef CLOCK_MONOTONIC
#error "This research benchmark requires POSIX CLOCK_MONOTONIC"
#endif

#define BENCH_POINTS 2'048U
#define BENCH_TRIALS 5U
#define BENCH_FAST_REPS 96U
#define BENCH_EXACT_REPS 3U

static volatile uint64_t benchmark_sink = 0U;

static uint64_t monotonic_ns(void)
{
    struct timespec ts = {0};

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
    {
        perror("clock_gettime");
        exit(EXIT_FAILURE);
    }

    return (uint64_t)ts.tv_sec * UINT64_C(1'000'000'000) + (uint64_t)ts.tv_nsec;
}

static void sort_ascending(double* values, size_t n)
{
    for (size_t i = 1U; i < n; ++i)
    {
        const double current = values[i];
        size_t j = i;

        while (j > 0U && values[j - 1U] > current)
        {
            values[j] = values[j - 1U];
            --j;
        }

        values[j] = current;
    }
}

/* One macro instantiation per native family; never demote long double. */
#define DEFINE_BENCHMARK(NAME, TYPE, NEXTAFTER_FN, PRINT_FORMAT, MANT_DIG) \
typedef struct NAME##_thresholds_t \
{ \
    TYPE value[LAYER_COUNT]; \
} NAME##_thresholds_t; \
static bool NAME##_initialize(NAME##_thresholds_t* table) \
{ \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        const uint32_t h = layer_geopotential_m[i]; \
        TYPE candidate = ((TYPE)EARTH_RADIUS_M * (TYPE)h) / \
                         (TYPE)(EARTH_RADIUS_M - h); \
        unsigned steps = 0U; \
        int cmp = NAME##_compare(candidate, h); \
        if (cmp == -2) \
            return false; \
        while (cmp < 0) \
        { \
            candidate = NEXTAFTER_FN(candidate, (TYPE)INFINITY); \
            if (++steps > MAX_THRESHOLD_ADJUSTMENTS) \
                return false; \
            cmp = NAME##_compare(candidate, h); \
            if (cmp == -2) \
                return false; \
        } \
        TYPE prev = NEXTAFTER_FN(candidate, -(TYPE)INFINITY); \
        cmp = NAME##_compare(prev, h); \
        if (cmp == -2) \
            return false; \
        while (cmp >= 0) \
        { \
            candidate = prev; \
            prev = NEXTAFTER_FN(candidate, -(TYPE)INFINITY); \
            if (++steps > MAX_THRESHOLD_ADJUSTMENTS) \
                return false; \
            cmp = NAME##_compare(prev, h); \
            if (cmp == -2) \
                return false; \
        } \
        table->value[i] = candidate; \
    } \
    return true; \
} \
static int NAME##_fast_layer(TYPE z, const NAME##_thresholds_t* thresholds) \
{ \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        if (z < thresholds->value[i]) \
            return (int)i; \
    } \
    return (int)LAYER_COUNT; \
} \
static void NAME##_populate(TYPE* values, const NAME##_thresholds_t* thresholds) \
{ \
    uint64_t state = UINT64_C(0x42b7ad9e6c5102d3); \
    for (unsigned i = 0U; i < BENCH_POINTS; ++i) \
    { \
        state = state * UINT64_C(2'862'933'555'777'941'757) + \
                      UINT64_C(3'037'000'493); \
        values[i] = (TYPE)((state >> 17U) % UINT64_C(86'000'001)) / (TYPE)1'000; \
    } \
    unsigned n = 0U; \
    values[n++] = (TYPE)0; \
    values[n++] = (TYPE)10'000; \
    values[n++] = (TYPE)80'000; \
    values[n++] = NEXTAFTER_FN((TYPE)80'000, -(TYPE)INFINITY); \
    values[n++] = NEXTAFTER_FN((TYPE)80'000, (TYPE)INFINITY); \
    values[n++] = (TYPE)86'000; \
    values[n++] = NEXTAFTER_FN((TYPE)86'000, -(TYPE)INFINITY); \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        const TYPE threshold = thresholds->value[i]; \
        const TYPE predecessor = NEXTAFTER_FN(threshold, -(TYPE)INFINITY); \
        values[n++] = predecessor; \
        values[n++] = threshold; \
        values[n++] = NEXTAFTER_FN(threshold, (TYPE)INFINITY); \
        values[n++] = NEXTAFTER_FN(predecessor, -(TYPE)INFINITY); \
    } \
} \
static bool NAME##_verify(const TYPE* values, const NAME##_thresholds_t* thresholds) \
{ \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        const uint32_t h = layer_geopotential_m[i]; \
        const TYPE at = thresholds->value[i]; \
        const TYPE before = NEXTAFTER_FN(at, -(TYPE)INFINITY); \
        if (NAME##_compare(at, h) < 0 || NAME##_compare(before, h) != -1) \
            return false; \
        if (NAME##_fast_layer(at, thresholds) != (int)i + 1 || \
            NAME##_fast_layer(before, thresholds) != (int)i) \
            return false; \
        printf("THRESHOLD,%s,%u," PRINT_FORMAT "," PRINT_FORMAT "\n", \
               #NAME, h, at, before); \
    } \
    for (unsigned i = 0U; i < BENCH_POINTS; ++i) \
    { \
        const int exact = NAME##_layer(values[i]); \
        const int quick = NAME##_fast_layer(values[i], thresholds); \
        if (exact < 0 || exact != quick) \
        { \
            fprintf(stderr, "FAIL: %s point %u: exact=%d fast=%d\n", \
                    #NAME, i, exact, quick); \
            return false; \
        } \
    } \
    printf("VERIFIED,%s,%u,6\n", #NAME, BENCH_POINTS); \
    return true; \
} \
static uint64_t NAME##_time(const TYPE* values, const NAME##_thresholds_t* thresholds, \
                            bool fast, unsigned repetitions) \
{ \
    uint64_t sum = 0U; \
    const volatile TYPE* measured_inputs = values; \
    const uint64_t started = monotonic_ns(); \
    for (unsigned rep = 0U; rep < repetitions; ++rep) \
    { \
        for (unsigned i = 0U; i < BENCH_POINTS; ++i) \
        { \
            const TYPE z = measured_inputs[i]; \
            const int layer = fast ? NAME##_fast_layer(z, thresholds) \
                                   : NAME##_layer(z); \
            sum += (uint64_t)(layer + 1); \
        } \
    } \
    const uint64_t stopped = monotonic_ns(); \
    benchmark_sink ^= sum; \
    return stopped - started; \
} \
static bool NAME##_run(void) \
{ \
    const uint64_t initialize_started = monotonic_ns(); \
    NAME##_thresholds_t thresholds = {0}; \
    if (!NAME##_initialize(&thresholds)) \
        return false; \
    const uint64_t initialize_ns = monotonic_ns() - initialize_started; \
    TYPE values[BENCH_POINTS] = {0}; \
    NAME##_populate(values, &thresholds); \
    if (!NAME##_verify(values, &thresholds)) \
        return false; \
    double fast_samples[BENCH_TRIALS] = {0}; \
    double exact_samples[BENCH_TRIALS] = {0}; \
    (void)NAME##_time(values, &thresholds, true, 1U); \
    (void)NAME##_time(values, &thresholds, false, 1U); \
    for (unsigned t = 0U; t < BENCH_TRIALS; ++t) \
    { \
        uint64_t elapsed_fast = 0U; \
        uint64_t elapsed_exact = 0U; \
        if ((t & 1U) == 0U) \
        { \
            elapsed_fast = NAME##_time(values, &thresholds, true, BENCH_FAST_REPS); \
            elapsed_exact = NAME##_time(values, &thresholds, false, BENCH_EXACT_REPS); \
        } \
        else \
        { \
            elapsed_exact = NAME##_time(values, &thresholds, false, BENCH_EXACT_REPS); \
            elapsed_fast = NAME##_time(values, &thresholds, true, BENCH_FAST_REPS); \
        } \
        fast_samples[t] = (double)elapsed_fast / \
                          (double)(BENCH_POINTS * BENCH_FAST_REPS); \
        exact_samples[t] = (double)elapsed_exact / \
                           (double)(BENCH_POINTS * BENCH_EXACT_REPS); \
    } \
    sort_ascending(fast_samples, BENCH_TRIALS); \
    sort_ascending(exact_samples, BENCH_TRIALS); \
    const double fast_ns = fast_samples[BENCH_TRIALS / 2U]; \
    const double exact_ns = exact_samples[BENCH_TRIALS / 2U]; \
    if (fast_ns <= 0.0 || exact_ns <= 0.0) \
        return false; \
    printf("TIME,%s,%d,%zu,%" PRIu64 ",%.6f,%.6f,%.3f\n", \
           #NAME, (MANT_DIG), sizeof(TYPE), initialize_ns, fast_ns, exact_ns, \
           exact_ns / fast_ns); \
    return true; \
}

DEFINE_BENCHMARK(float, float, nextafterf, "%a", FLT_MANT_DIG)
DEFINE_BENCHMARK(double, double, nextafter, "%a", DBL_MANT_DIG)
DEFINE_BENCHMARK(long_double, long double, nextafterl, "%La", LDBL_MANT_DIG)

int main(void)
{
    if (FLT_RADIX != 2 || fegetround() != FE_TONEAREST ||
        FLT_MANT_DIG > (int)MAX_SIGNIFICAND_BITS ||
        DBL_MANT_DIG > (int)MAX_SIGNIFICAND_BITS ||
        LDBL_MANT_DIG > (int)MAX_SIGNIFICAND_BITS)
    {
        fputs("UNSUPPORTED: binary radix, FE_TONEAREST, p<=192 required\n", stderr);
        return EXIT_FAILURE;
    }

    puts("BENCHMARK,scientific-reference-only,do-not-use-as-production-claim");
    printf("SETTINGS,%u,%u,%u,%u\n", BENCH_POINTS, BENCH_TRIALS,
           BENCH_FAST_REPS, BENCH_EXACT_REPS);

    if (!float_run() || !double_run() || !long_double_run())
    {
        fputs("FAIL: initialization, exact comparison, or benchmark\n", stderr);
        return EXIT_FAILURE;
    }

    printf("SINK,%" PRIu64 "\n", benchmark_sink);
    return EXIT_SUCCESS;
}
