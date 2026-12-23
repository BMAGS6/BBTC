/**
 * @file
 * @brief Developer-only latency baseline for the opt-in USSA76 A2 result.
 *
 * @details A2-VVUQ-1a records the elapsed CLOCK_MONOTONIC duration for a
 * bounded number of calls at source-relevant geometric altitudes. Each
 * precision family is measured independently, using its native evaluator
 * and native result structure. No projectile, weapon, or firing-solution
 * model is involved.
 *
 * This program does NOT estimate accuracy, validate an error bound, or
 * certify real-time suitability. Wall-clock samples are affected by CPU
 * frequency scaling, thermal conditions, process scheduling, caches,
 * compiler options and dynamic-library implementations. Report enough
 * environment metadata externally to make comparisons interpretable.
 *
 * One warm-up evaluation precedes each timed block. The evaluator is an
 * external linked function, and the accumulated kinetic temperature is
 * published to a volatile observable after the loop, preventing a compiler
 * from deleting the calls as unused computations. The checksum is not a
 * numerical oracle; source-anchored tests and independent VVUQ are separate.
 *
 * Usage: bbtc_vv_ussa76_a2_benchmark [repetitions]
 *            [--family=all|float|double|long_double] [--altitude-m=Z]
 *   repetitions: positive decimal integer (default 5, maximum 100000)
 *   altitude-m: one of the fixed source-relevant probe altitudes below.
 *
 * A per-family, per-altitude filter allows a Linux perf stat invocation to
 * profile exactly one workload. This prevents mixing A2 regions with very
 * different integration costs in the same hardware-counter observation.
 * Filters preserve the CSV schema, so a single selected workload produces
 * one header and one data row. No model result or timing method is changed.
 * Output: CSV on stdout; diagnostics and errors on stderr.
 *
 * Initial platform: Linux x86-64, corresponding to the opt-in atmosphere
 * model's current ABI and FE_TONEAREST requirements. ISO C23 source uses
 * the POSIX monotonic clock solely in this developer benchmark.
 */
#define _POSIX_C_SOURCE 200809L

#include <bbtc/external_ballistics/ussa76_a2.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <time.h>
#include <fenv.h>
#include <string.h>

#if __STDC_VERSION__ < 202311L
#   include <stdbool.h>
#endif

#ifdef __FAST_MATH__
#   error "Atmosphere VVUQ benchmark must not be built with -ffast-math"
#endif

/**
 * @brief Global observation sink, written outside all timed loops.
 *
 * @note This is deliberately not a thread-safe shared benchmark. The runner
 * launches it as an isolated single-threaded process. The volatile write is
 * used to preserve observable accumulation; it is not a timing primitive.
 */
static volatile long double observation_sink = 0.0L;

/**
 * @brief Geometric-altitude probes, in source units of metres.
 *
 * The probes include A2's lower endpoint, temperature-law transitions,
 * the 150-km onset of its defined H population, and the upper endpoint.
 * The exact 86-km A1/A2 dispatch ownership is tested elsewhere. These are
 * performance workloads, NOT acceptance tolerances or numerical witnesses.
 */
static const int altitudes_m[] =
{
    86'000, 91'000, 95'000, 100'000, 110'000, 115'000,
    120'000, 150'000, 200'000, 300'000, 500'000, 1'000'000
};

/**
 * @brief Parse a bounded decimal repetition count without silent truncation.
 *
 * Invalid input is rejected, rather than allowing a zero-work benchmark or
 * an accidentally unbounded run. errno is reset before strtoul because the
 * caller may have previously raised an unrelated library error.
 */
static bool parse_repetitions(const char* argument, unsigned long* out)
{
    if (argument == NULL || out == NULL || *argument == '\0' || *argument == '-')
        return false;

    errno = 0;
    char* end = NULL;
    const unsigned long parsed = strtoul(argument, &end, 10);
    if (errno != 0 || end == argument || *end != '\0' || parsed < 1ul || parsed > 100'000ul)
        return false;

    *out = parsed;
    return true;
}

/**
 * @brief Monotonic elapsed duration, in nanoseconds as long double.
 *
 * Avoid casting negative nanosecond differences to unsigned integers: the
 * second field may wrap across a whole-second boundary. Arithmetic is
 * performed after converting the individual clock differences to signed,
 * then to long double, which is sufficient for this bounded measurement.
 */
static long double elapsed_ns(const struct timespec* before, const struct timespec* after)
{
    return ((long double)after->tv_sec - (long double)before->tv_sec) * 1.0e9L
         + ((long double)after->tv_nsec - (long double)before->tv_nsec);
}

/**
 * @brief Instantiate one independently timed native floating-point family.
 *
 * The temporary result belongs to this invocation; no allocations, shared
 * A2 caches, or mutable model context exist. Every success must produce a
 * finite positive kinetic temperature and mass density. A failed evaluator
 * or nonmonotonic clock is a hard benchmark failure, never a zero-duration
 * success record. Conversion to long double occurs only after each native
 * evaluation block, for printing and to preserve its observable checksum.
 */
#define DEFINE_FAMILY_BENCHMARK(FAMILY, TYPE, SAMPLE, EVALUATE)                             \
static bool benchmark_##FAMILY(unsigned long repetitions, int selected_altitude_m)         \
{                                                                                          \
    for (size_t index = 0u; index < sizeof(altitudes_m) / sizeof(altitudes_m[0]); ++index) \
    {                                                                                      \
        if (selected_altitude_m != 0 && altitudes_m[index] != selected_altitude_m)          \
            continue;                                                                      \
        const TYPE altitude_m = (TYPE)altitudes_m[index];                                  \
        SAMPLE sample = {0};                                                               \
        if (EVALUATE(altitude_m, &sample) != BBTC_STATUS_SUCCESS)                           \
        {                                                                                  \
            fprintf(stderr, #FAMILY " warm-up failed at %d m\n", altitudes_m[index]);    \
            return false;                                                                  \
        }                                                                                  \
        TYPE temperature_sum = (TYPE)0;                                                    \
        struct timespec before = {0}, after = {0};                                         \
        if (clock_gettime(CLOCK_MONOTONIC, &before) != 0)                                   \
            return false;                                                                  \
        for (unsigned long rep = 0ul; rep < repetitions; ++rep)                             \
        {                                                                                  \
            if (EVALUATE(altitude_m, &sample) != BBTC_STATUS_SUCCESS)                       \
            {                                                                              \
                fprintf(stderr, #FAMILY " evaluation failed at %d m\n",                  \
                        altitudes_m[index]);                                               \
                return false;                                                              \
            }                                                                              \
            if (!isfinite(sample.kinetic_temperature_k)                                    \
                || !(sample.kinetic_temperature_k > (TYPE)0)                               \
                || !isfinite(sample.total_mass_density_kg_per_m3)                          \
                || !(sample.total_mass_density_kg_per_m3 > (TYPE)0))                       \
            {                                                                              \
                fprintf(stderr, #FAMILY " invalid result at %d m\n",                    \
                        altitudes_m[index]);                                               \
                return false;                                                              \
            }                                                                              \
            temperature_sum += sample.kinetic_temperature_k;                               \
        }                                                                                  \
        if (clock_gettime(CLOCK_MONOTONIC, &after) != 0)                                    \
            return false;                                                                  \
        const long double duration = elapsed_ns(&before, &after);                          \
        if (!isfinite(duration) || !(duration > 0.0L))                                     \
        {                                                                                  \
            fprintf(stderr, #FAMILY " invalid clock interval at %d m\n",                 \
                    altitudes_m[index]);                                                   \
            return false;                                                                  \
        }                                                                                  \
        observation_sink = (long double)temperature_sum;                                   \
        printf(#FAMILY ",%d,%lu,%.0Lf,%.6Lf,%.12Lg\n",                                   \
               altitudes_m[index], repetitions, duration,                                 \
               duration / (long double)repetitions, (long double)temperature_sum);          \
    }                                                                                      \
    return true;                                                                           \
}

DEFINE_FAMILY_BENCHMARK(float, float, bbtc_eb_ussa76_a2_sample_float_t,
                        bbtc_eb_ussa76_a2_evaluate_float)
DEFINE_FAMILY_BENCHMARK(double, double, bbtc_eb_ussa76_a2_sample_double_t,
                        bbtc_eb_ussa76_a2_evaluate_double)
DEFINE_FAMILY_BENCHMARK(long_double, long double, bbtc_eb_ussa76_a2_sample_long_double_t,
                        bbtc_eb_ussa76_a2_evaluate_long_double)

#undef DEFINE_FAMILY_BENCHMARK

/**
 * @brief Validate a filter against the benchmark's intentionally fixed probes.
 *
 * Keeping filters constrained to this set makes profile names, CSV rows and
 * recorded experiment configurations comparable across compiler families.
 */
static bool parse_altitude(const char* input, int* out_altitude)
{
    if (input == NULL || out_altitude == NULL || *input == '\0')
        return false;

    errno = 0;
    char* end = NULL;
    const long requested = strtol(input, &end, 10);
    if (errno != 0 || end == input || *end != '\0')
        return false;

    for (size_t i = 0u; i < sizeof(altitudes_m) / sizeof(altitudes_m[0]); ++i)
    {
        if (requested == (long)altitudes_m[i])
        {
            *out_altitude = altitudes_m[i];
            return true;
        }
    }
    return false;
}

/**
 * @brief CSV benchmark entry point; nonzero on an invalid or failed workload.
 *
 * Parameter parsing is independent of floating-point arithmetic; no native
 * value passes through double. Exactly one positive integer repetition count
 * may be supplied. The family/altitude filters are optional and order-free.
 */
int main(int argc, char** argv)
{
    unsigned long repetitions = 5ul;
    int selected_altitude_m = 0; /* Zero = all probes; zero is not a probe. */
    const char* selected_family = "all";
    bool have_repetitions = false;
    bool have_family = false;
    bool have_altitude = false;

    for (int i = 1; i < argc; ++i)
    {
        const char* argument = argv[i];
        if (strncmp(argument, "--family=", 9u) == 0)
        {
            if (have_family)
                goto usage;
            selected_family = argument + 9;
            if (strcmp(selected_family, "all") != 0
                && strcmp(selected_family, "float") != 0
                && strcmp(selected_family, "double") != 0
                && strcmp(selected_family, "long_double") != 0)
                goto usage;
            have_family = true;
        }
        else if (strncmp(argument, "--altitude-m=", 13u) == 0)
        {
            if (have_altitude || !parse_altitude(argument + 13, &selected_altitude_m))
                goto usage;
            have_altitude = true;
        }
        else if (argument[0] != '-' && !have_repetitions)
        {
            if (!parse_repetitions(argument, &repetitions))
                goto usage;
            have_repetitions = true;
        }
        else
        {
            goto usage;
        }
    }

    if (fegetround() != FE_TONEAREST)
    {
        fprintf(stderr, "benchmark requires FE_TONEAREST\n");
        return EXIT_FAILURE;
    }

    puts("family,geometric_altitude_m,repetitions,elapsed_ns,ns_per_evaluation,temperature_checksum_k");

    if (((strcmp(selected_family, "all") == 0 || strcmp(selected_family, "float") == 0)
          && !benchmark_float(repetitions, selected_altitude_m))
        || ((strcmp(selected_family, "all") == 0 || strcmp(selected_family, "double") == 0)
          && !benchmark_double(repetitions, selected_altitude_m))
        || ((strcmp(selected_family, "all") == 0 || strcmp(selected_family, "long_double") == 0)
          && !benchmark_long_double(repetitions, selected_altitude_m)))
        return EXIT_FAILURE;

    /* The sink is read once to preserve observable benchmark results. */
    if (!isfinite(observation_sink))
        return EXIT_FAILURE;

    return EXIT_SUCCESS;

usage:
    fprintf(stderr,
            "usage: %s [repetitions: 1..100000] "
            "[--family=all|float|double|long_double] [--altitude-m=Z]\n",
            argv[0]);
    return EXIT_FAILURE;
}
