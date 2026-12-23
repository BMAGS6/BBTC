/**
 * @file
 * @brief Developer-only latency comparison of the USSA76 lower atmosphere.
 *
 * @details
 * A1-VVUQ-1a: measure three existing paths at representative geometric
 * altitudes: A1 directly; A1/A2 altitude dispatch (A1-owned region only);
 * and local world-coordinate dispatch. This benchmark introduces no new
 * atmospheric law, and does not modify any production interfaces.
 *
 * The reported mean is an elapsed CLOCK_MONOTONIC block divided by its
 * repetition count. This is an observational baseline, not a latency SLA,
 * confidence interval, model-accuracy oracle or hard real-time guarantee.
 *
 * One initialized A1 context is reused for each family. A deterministic
 * vertical world vector maps (0,0,Z) to the exact geometric altitude Z.
 * All three paths perform the same successful A1 atmospheric evaluation.
 *
 * Usage:
 *   ussa76_a1_world_benchmark [repetitions]
 *       [--family=all|float|double|long_double]
 *       [--path=all|direct|dispatch|world]
 *       [--altitude-m=0|1000|5000|11000|20000|50000|85000|85999|86000]
 *
 * Output: CSV on stdout, errors on stderr. Use independent process runs for
 * statistical comparisons. Benchmark on Linux/x86-64 with FE_TONEAREST.
 */

#define _POSIX_C_SOURCE 200809L

#include <bbtc/external_ballistics/ussa76_a1.h>
#include <bbtc/external_ballistics/ussa76_dispatch.h>
#include <bbtc/external_ballistics/ussa76_world.h>

#include <errno.h>
#include <fenv.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if __STDC_VERSION__ < 202311L
#   include <stdbool.h>
#endif

#ifdef __FAST_MATH__
#   error "A1 VVUQ benchmark requires strict floating-point semantics"
#endif

/** Published outside timed loops to prevent dead-code elimination. */
static volatile long double observation_sink = 0.0L;

/** Deliberate lower-atmosphere workloads, in geometric metres. */
static const int probe_altitudes_m[] =
{
    0, 1000, 5000, 11000, 20000, 50000, 85000, 85999, 86000
};

typedef enum benchmark_path_e
{
    BENCH_DIRECT = 0,
    BENCH_DISPATCH = 1,
    BENCH_WORLD = 2
} benchmark_path_e;

static const char* const path_names[] = { "direct", "dispatch", "world" };

/** Parse bounded decimal input without silently ignoring trailing characters. */
static bool parse_unsigned(const char* argument, unsigned long upper, unsigned long* out)
{
    if (argument == NULL || out == NULL || *argument == '\0' || *argument == '-')
        return false;

    errno = 0;
    char* end = NULL;
    const unsigned long value = strtoul(argument, &end, 10);
    if (errno != 0 || end == argument || *end != '\0' || value > upper)
        return false;

    *out = value;
    return true;
}

static long double elapsed_ns(const struct timespec* before, const struct timespec* after)
{
    return ((long double)after->tv_sec - (long double)before->tv_sec) * 1.0e9L
        + ((long double)after->tv_nsec - (long double)before->tv_nsec);
}

typedef struct benchmark_options_t
{
    unsigned long repetitions;
    const char* family;
    const char* path;
    int altitude_m;
    bool altitude_filtered;
} benchmark_options_t;

static bool accept_family(const benchmark_options_t* opts, const char* family)
{
    return strcmp(opts->family, "all") == 0 || strcmp(opts->family, family) == 0;
}

static bool accept_path(const benchmark_options_t* opts, const char* path)
{
    return strcmp(opts->path, "all") == 0 || strcmp(opts->path, path) == 0;
}

/**
 * Instantiate a distinct native-precision execution path. A successful call
 * must provide a physical lower-atmosphere density and temperature. For a
 * tagged result, the region must be LOWER, including at precisely 86 km.
 *
 * Path choice is loop-invariant. Each run warms the library once and then
 * evaluates one identical input repeatedly. No checksum accumulation is
 * performed inside the timed loop: repeated native-float additions can drift
 * substantially and would measure the accumulation alongside the evaluator.
 * Every result is validated while timed, as a checked consumer would do.
 * The single final validated temperature is multiplied by the known count
 * outside the timed loop to produce a reproducible, non-oracle checksum.
 * Optional future work can isolate the cost of result validation.
 */
#define DEFINE_BENCHMARK_FAMILY(                                                \
    FAMILY, TYPE, CONTEXT, A1_SAMPLE, DISPATCH_SAMPLE, WORLD_MAP, WORLD_VECTOR, \
    A1_INIT, A1_EVAL, DISPATCH_EVAL, WORLD_EVAL                                  \
)                                                                               \
static bool benchmark_##FAMILY(const benchmark_options_t* opts)                 \
{                                                                               \
    if (!accept_family(opts, #FAMILY))                                         \
        return true;                                                            \
                                                                                \
    CONTEXT ctx = {0};                                                          \
    if (A1_INIT(&ctx) != BBTC_STATUS_SUCCESS)                                  \
    {                                                                           \
        fprintf(stderr, #FAMILY " A1 context initialization failed\n");       \
        return false;                                                           \
    }                                                                           \
                                                                                \
    WORLD_MAP mapping = {0};                                                    \
    mapping.lower_context = &ctx;                                               \
    mapping.up_world_unit.z = (TYPE)1;                                         \
                                                                                \
    for (size_t a = 0u; a < sizeof(probe_altitudes_m) / sizeof(probe_altitudes_m[0]); ++a)\
    {                                                                           \
        const int altitude_integer = probe_altitudes_m[a];                      \
        if (opts->altitude_filtered && opts->altitude_m != altitude_integer)    \
            continue;                                                           \
        const TYPE altitude = (TYPE)altitude_integer;                            \
        const WORLD_VECTOR position = { .x = (TYPE)0, .y = (TYPE)0, .z = altitude };\
                                                                                \
        for (unsigned path = BENCH_DIRECT; path <= BENCH_WORLD; ++path)          \
        {                                                                       \
            if (!accept_path(opts, path_names[path]))                          \
                continue;                                                       \
                                                                                \
            A1_SAMPLE direct = {0};                                             \
            DISPATCH_SAMPLE tagged = {0};                                       \
            TYPE temperature = (TYPE)0;                                         \
            struct timespec before = {0};                                       \
            struct timespec after = {0};                                        \
                                                                                \
            for (unsigned long rep = 0ul; rep <= opts->repetitions; ++rep)      \
            {                                                                   \
                if (rep == 1ul && clock_gettime(CLOCK_MONOTONIC, &before) != 0) \
                    return false;                                               \
                                                                                \
                bbtc_status_e status = BBTC_STATUS_SUCCESS;                     \
                if (path == BENCH_DIRECT)                                       \
                {                                                               \
                    status = A1_EVAL(&ctx, altitude, &direct);                   \
                    temperature = direct.temperature_k;                        \
                    if (!(direct.air_density_kg_per_m3 > (TYPE)0))              \
                        status = BBTC_STATUS_NUMERICAL_FAILURE;                \
                }                                                               \
                else if (path == BENCH_DISPATCH)                                \
                {                                                               \
                    status = DISPATCH_EVAL(&ctx, altitude, &tagged);            \
                    temperature = tagged.lower.temperature_k;                  \
                    if (tagged.region != BBTC_EB_USSA76_REGION_LOWER            \
                        || !(tagged.lower.air_density_kg_per_m3 > (TYPE)0))     \
                    {                                                           \
                        status = BBTC_STATUS_NUMERICAL_FAILURE;                \
                    }                                                           \
                }                                                               \
                else                                                            \
                {                                                               \
                    status = WORLD_EVAL(&mapping, &position, (TYPE)0, &tagged);  \
                    temperature = tagged.lower.temperature_k;                  \
                    if (tagged.region != BBTC_EB_USSA76_REGION_LOWER            \
                        || !(tagged.lower.air_density_kg_per_m3 > (TYPE)0))     \
                    {                                                           \
                        status = BBTC_STATUS_NUMERICAL_FAILURE;                \
                    }                                                           \
                }                                                               \
                                                                                \
                if (status != BBTC_STATUS_SUCCESS || !isfinite(temperature)    \
                    || !(temperature > (TYPE)0))                                 \
                {                                                               \
                    fprintf(stderr, #FAMILY " %s failed at %d m (status %d)\n",\
                            path_names[path], altitude_integer, (int)status);  \
                    return false;                                               \
                }                                                               \
            }                                                                   \
            if (clock_gettime(CLOCK_MONOTONIC, &after) != 0)                   \
                return false;                                                   \
                                                                                \
            const long double elapsed = elapsed_ns(&before, &after);            \
            if (!isfinite(elapsed) || !(elapsed > 0.0L))                       \
            {                                                                   \
                fprintf(stderr, #FAMILY " invalid timer at %d m\n", altitude_integer);\
                return false;                                                   \
            }                                                                   \
                                                                                \
            /* Do not repeatedly accumulate a native-float checksum:         \
             * rounding drift would masquerade as evaluator error. Scaling  \
             * the last successfully validated temperature outside the      \
             * timed block also avoids charging checksum work to the model. \
             * This checks a deterministic identical-input workload only;    \
             * it does not independently certify atmospheric accuracy.      \
             */                                                                \
            const long double checksum_k = (long double)temperature            \
                * (long double)opts->repetitions;                               \
            observation_sink = checksum_k;                                      \
            printf(#FAMILY ",%s,%d,%lu,%.0Lf,%.6Lf,%.12Lg\n",                \
                   path_names[path], altitude_integer, opts->repetitions,      \
                   elapsed, elapsed / (long double)opts->repetitions,          \
                   checksum_k);                                                \
        }                                                                       \
    }                                                                           \
    return true;                                                                \
}

DEFINE_BENCHMARK_FAMILY(
    float, float,
    bbtc_eb_ussa76_a1_float_t,
    bbtc_eb_atmosphere_sample_float_t,
    bbtc_eb_ussa76_dispatch_sample_float_t,
    bbtc_eb_ussa76_world_float_t,
    bbtc_eb_vec3_float_t,
    bbtc_eb_ussa76_a1_init_float,
    bbtc_eb_ussa76_a1_evaluate_float,
    bbtc_eb_ussa76_dispatch_float,
    bbtc_eb_ussa76_world_evaluate_float
)
DEFINE_BENCHMARK_FAMILY(
    double, double,
    bbtc_eb_ussa76_a1_double_t,
    bbtc_eb_atmosphere_sample_double_t,
    bbtc_eb_ussa76_dispatch_sample_double_t,
    bbtc_eb_ussa76_world_double_t,
    bbtc_eb_vec3_double_t,
    bbtc_eb_ussa76_a1_init_double,
    bbtc_eb_ussa76_a1_evaluate_double,
    bbtc_eb_ussa76_dispatch_double,
    bbtc_eb_ussa76_world_evaluate_double
)
DEFINE_BENCHMARK_FAMILY(
    long_double, long double,
    bbtc_eb_ussa76_a1_long_double_t,
    bbtc_eb_atmosphere_sample_long_double_t,
    bbtc_eb_ussa76_dispatch_sample_long_double_t,
    bbtc_eb_ussa76_world_long_double_t,
    bbtc_eb_vec3_long_double_t,
    bbtc_eb_ussa76_a1_init_long_double,
    bbtc_eb_ussa76_a1_evaluate_long_double,
    bbtc_eb_ussa76_dispatch_long_double,
    bbtc_eb_ussa76_world_evaluate_long_double
)

#undef DEFINE_BENCHMARK_FAMILY

/** Parse a deliberately finite, explicit set of benchmark workloads. */
int main(int argc, char** argv)
{
    benchmark_options_t opts =
    {
        .repetitions = 10000ul,
        .family = "all",
        .path = "all",
        .altitude_m = 0,
        .altitude_filtered = false
    };

    bool count_supplied = false;
    for (int i = 1; i < argc; ++i)
    {
        const char* argument = argv[i];
        if (strncmp(argument, "--family=", 9) == 0)
            opts.family = argument + 9;
        else if (strncmp(argument, "--path=", 7) == 0)
            opts.path = argument + 7;
        else if (strncmp(argument, "--altitude-m=", 13) == 0)
        {
            unsigned long parsed = 0ul;
            if (!parse_unsigned(argument + 13, 86000ul, &parsed))
                return EXIT_FAILURE;
            opts.altitude_m = (int)parsed;
            opts.altitude_filtered = true;
        }
        else if (!count_supplied && parse_unsigned(argument, 1000000ul, &opts.repetitions))
            count_supplied = true;
        else
        {
            fprintf(stderr, "unrecognized benchmark argument: %s\n", argument);
            return EXIT_FAILURE;
        }
    }

    if (opts.repetitions < 1ul
        || (strcmp(opts.family, "all") != 0 && strcmp(opts.family, "float") != 0
            && strcmp(opts.family, "double") != 0 && strcmp(opts.family, "long_double") != 0)
        || (strcmp(opts.path, "all") != 0 && strcmp(opts.path, "direct") != 0
            && strcmp(opts.path, "dispatch") != 0 && strcmp(opts.path, "world") != 0))
    {
        fprintf(stderr, "invalid repetition, family or path\n");
        return EXIT_FAILURE;
    }
    if (opts.altitude_filtered)
    {
        bool known = false;
        for (size_t i = 0u; i < sizeof(probe_altitudes_m)/sizeof(probe_altitudes_m[0]); ++i)
            known |= opts.altitude_m == probe_altitudes_m[i];
        if (!known)
        {
            fprintf(stderr, "altitude is not an available probe\n");
            return EXIT_FAILURE;
        }
    }
    if (fegetround() != FE_TONEAREST)
    {
        fprintf(stderr, "FE_TONEAREST is required\n");
        return EXIT_FAILURE;
    }

    puts("family,path,geometric_altitude_m,repetitions,elapsed_ns,ns_per_evaluation,temperature_checksum_k");
    if (!benchmark_float(&opts) || !benchmark_double(&opts)
        || !benchmark_long_double(&opts) || !isfinite(observation_sink))
    {
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
