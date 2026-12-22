/**
 * @file
 * @brief A2-P1 source-anchored upper-atmosphere temperature regression.
 *
 * @details The expected decimal temperatures were computed separately at
 * high precision from the published U.S. Standard Atmosphere, 1976 equations
 * (25), (27), (29), and (31), *not* using the production C implementation.
 * These point tests are implementation regression screens, not global error
 * bounds or a certification of native libm accuracy on other platforms.
 *
 * All test altitudes are exact integers within the integer precision of
 * native float, double, and long double, so sharing this reference table
 * does not demote any tested altitude. The implementation itself uses
 * native types throughout; only test output comparisons widen to long double.
 */
#include "../src/external/ussa76_a2_temperature_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <fenv.h>
#include <math.h>

/** Pinned, independent mathematical witnesses for all four temperature laws. */
typedef struct a2_temperature_reference_t
{
    long double kinetic_temperature_k;
    int geometric_altitude_m;
}
a2_temperature_reference_t;

static const a2_temperature_reference_t references[] =
{
    {
        .geometric_altitude_m = 86'000,
        .kinetic_temperature_k = 186.8673L
    },
    {
        .geometric_altitude_m = 91'000,
        .kinetic_temperature_k = 186.8673L
    },
    {
        .geometric_altitude_m = 95'000,
        .kinetic_temperature_k = 188.41827640311324503035546609418009L
    },
    {
        .geometric_altitude_m = 100'000,
        .kinetic_temperature_k = 195.08134433524690182143874227726145L
    },
    {
        .geometric_altitude_m = 105'000,
        .kinetic_temperature_k = 208.83519428216185123687932409126583L
    },
    {
        .geometric_altitude_m = 110'000,
        .kinetic_temperature_k = 240.0L
    },
    {
        .geometric_altitude_m = 115'000,
        .kinetic_temperature_k = 300.0L
    },
    {
        .geometric_altitude_m = 120'000,
        .kinetic_temperature_k = 360.0L
    },
    {
        .geometric_altitude_m = 130'000,
        .kinetic_temperature_k = 469.26797841934203069531443433213724L
    },
    {
        .geometric_altitude_m = 150'000,
        .kinetic_temperature_k = 634.39203311135354791763186647107133L
    },
    {
        .geometric_altitude_m = 200'000,
        .kinetic_temperature_k = 854.55909079805502947911243525627929L
    },
    {
        .geometric_altitude_m = 300'000,
        .kinetic_temperature_k = 976.00780168318887352319261053745155L
    },
    {
        .geometric_altitude_m = 500'000,
        .kinetic_temperature_k = 999.23560176261506862784428985482807L
    },
    {
        .geometric_altitude_m = 1'000'000,
        .kinetic_temperature_k = 999.99968559811175187557689680883440L
    }
};

static int report_failure(const char* family, int step)
{
    fprintf(stderr, "FAIL: USSA76 A2 temperature %s: check %d\n", family, step);
    return step;
}

/**
 * Native-family testing uses one generated function per type, without
 * reinterpreting a pointer or passing a native value through double.
 * Boundary predecessors/successors are computed with each family's native
 * nextafter function so even the first representable out-of-domain values
 * exercise the correct evaluator.
 */
#define DEFINE_A2_TEST(NAME, TYPE, EVALUATE, NEXTAFTER, ABS_TOLERANCE)                    \
static int check_##NAME(void)                                                             \
{                                                                                         \
    TYPE temperature = (TYPE)NAN;                                                         \
                                                                                          \
    if (EVALUATE((TYPE)86'000.0, NULL) != BBTC_STATUS_INVALID_ARGUMENT)                   \
        return report_failure(#NAME, 1);                                                  \
                                                                                          \
    if (EVALUATE((TYPE)NAN, &temperature) != BBTC_STATUS_NAN_INPUT                        \
        || temperature != (TYPE)0.0 || signbit(temperature))                              \
        return report_failure(#NAME, 2);                                                  \
                                                                                          \
    temperature = (TYPE)NAN;                                                              \
    if (EVALUATE((TYPE)INFINITY, &temperature) != BBTC_STATUS_NONFINITE_INPUT             \
        || temperature != (TYPE)0.0 || signbit(temperature))                              \
        return report_failure(#NAME, 3);                                                  \
                                                                                          \
    temperature = (TYPE)NAN;                                                              \
    if (EVALUATE((TYPE)-INFINITY, &temperature) != BBTC_STATUS_NONFINITE_INPUT            \
        || temperature != (TYPE)0.0 || signbit(temperature))                              \
        return report_failure(#NAME, 4);                                                  \
                                                                                          \
    temperature = (TYPE)NAN;                                                              \
    if (EVALUATE(NEXTAFTER((TYPE)86'000, -(TYPE)INFINITY), &temperature)                  \
            != BBTC_STATUS_OUTSIDE_DOMAIN                                                 \
        || temperature != (TYPE)0.0 || signbit(temperature))                              \
        return report_failure(#NAME, 5);                                                  \
                                                                                          \
    temperature = (TYPE)NAN;                                                              \
    if (EVALUATE(NEXTAFTER((TYPE)1'000'000, (TYPE)INFINITY), &temperature)                \
            != BBTC_STATUS_OUTSIDE_DOMAIN                                                 \
        || temperature != (TYPE)0.0 || signbit(temperature))                              \
        return report_failure(#NAME, 6);                                                  \
                                                                                          \
    for (size_t i = 0u; i < sizeof(references) / sizeof(references[0]); ++i)              \
    {                                                                                     \
        temperature = (TYPE)NAN;                                                          \
        const bbtc_status_e evaluation_status =                                           \
            EVALUATE((TYPE)references[i].geometric_altitude_m, &temperature);             \
        if (evaluation_status != BBTC_STATUS_SUCCESS)                                     \
        {                                                                                 \
            fprintf(stderr, "A2 %s: altitude %d m, status %d (%s), rounding %d, "         \
                    "temperature %.18Lg K\n", #NAME, references[i].geometric_altitude_m,  \
                    (int)evaluation_status, bbtc_status_string(evaluation_status),        \
                    fegetround(), (long double)temperature);                              \
            return report_failure(#NAME, 7);                                              \
        }                                                                                 \
                                                                                          \
        if (!isfinite(temperature) || !(temperature > (TYPE)0.0)                          \
            || fabsl((long double)temperature - references[i].kinetic_temperature_k)      \
                   > (ABS_TOLERANCE))                                                     \
        {                                                                                 \
            fprintf(stderr, "A2 %s: altitude %d m, actual %.18Lg K, expected %.18Lg K\n", \
                    #NAME, references[i].geometric_altitude_m,                            \
                    (long double)temperature, references[i].kinetic_temperature_k);       \
            return report_failure(#NAME, 8);                                              \
        }                                                                                 \
    }                                                                                     \
                                                                                          \
    /* Repeated stateless calls must produce the same native result. */                   \
    TYPE first = (TYPE)0.0;                                                               \
    TYPE second = (TYPE)0.0;                                                              \
    if (EVALUATE((TYPE)150'000, &first) != BBTC_STATUS_SUCCESS                            \
        || EVALUATE((TYPE)150'000, &second) != BBTC_STATUS_SUCCESS                        \
        || first != second)                                                               \
        return report_failure(#NAME, 9);                                                  \
                                                                                          \
    /* On both sides of 91 km the source temperature equals T_8. */                       \
    if (EVALUATE(NEXTAFTER((TYPE)91'000, -(TYPE)INFINITY), &temperature)                  \
            != BBTC_STATUS_SUCCESS                                                        \
        || fabsl((long double)temperature - 186.8673L) > (ABS_TOLERANCE))                 \
        return report_failure(#NAME, 10);                                                 \
                                                                                          \
    /* Rounded ellipse coefficients do not equal exactly 240 K at 110 km. */              \
    if (EVALUATE(NEXTAFTER((TYPE)110'000, -(TYPE)INFINITY), &temperature)                 \
            != BBTC_STATUS_SUCCESS                                                        \
        || !(temperature < (TYPE)240.0)                                                   \
        || !(temperature > (TYPE)239.9))                                                  \
        return report_failure(#NAME, 11);                                                 \
                                                                                          \
    if (EVALUATE((TYPE)120'000, &temperature) != BBTC_STATUS_SUCCESS                      \
        || temperature != (TYPE)360.0)                                                    \
        return report_failure(#NAME, 12);                                                 \
                                                                                          \
    /* FE_TONEAREST is a precondition and failure clears nonnull output. */               \
    const int original_rounding = fegetround();                                           \
    if (original_rounding != FE_TONEAREST || fesetround(FE_UPWARD) != 0)                  \
        return report_failure(#NAME, 13);                                                 \
                                                                                          \
    temperature = (TYPE)NAN;                                                              \
    const bbtc_status_e wrong_rounding = EVALUATE((TYPE)95'000, &temperature);            \
    const int restore = fesetround(original_rounding);                                    \
    if (restore != 0 || wrong_rounding != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION         \
        || temperature != (TYPE)0.0 || signbit(temperature))                              \
        return report_failure(#NAME, 14);                                                 \
                                                                                          \
    return 0;                                                                             \
}

/* Bounded absolute screens; these are not empirical global ULP bounds. */
DEFINE_A2_TEST(float, float, bbtc_eb_ussa76_a2_temperature_float,
               nextafterf, 3.0e-4L)

DEFINE_A2_TEST(double, double, bbtc_eb_ussa76_a2_temperature_double,
               nextafter, 4.0e-11L)

DEFINE_A2_TEST(long_double, long double, bbtc_eb_ussa76_a2_temperature_long_double,
               nextafterl, 4.0e-11L)

#undef DEFINE_A2_TEST

int main(void)
{
    if (fegetround() != FE_TONEAREST)
    {
        fprintf(stderr, "A2 temperature tests require FE_TONEAREST\n");
        return EXIT_FAILURE;
    }

    if (check_float() || check_double() || check_long_double())
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
