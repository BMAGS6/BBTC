/**
 * @file
 * @brief Production-focused direct USSA76 A1 init/evaluation regression.
 *
 * @details Checks all three native types without narrowing the inputs that
 * reach model functions. Published boundary literals are independent pinned
 * witnesses; absolute/relative checks are finite regression screens, not
 * mathematical global bounds.
 */
#include <bbtc/external_ballistics/ussa76_a1.h>

#include <fenv.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

static int report_failure(const char* family, int step)
{
    fprintf(stderr, "FAIL: USSA76 A1 %s: check %d\n", family, step);
    return step;
}

static int approximate(long double observed, long double expected, long double relative)
{
    return fabsl(observed - expected) <= relative * fabsl(expected);
}

#define DEFINE_A1_TEST(NAME, TYPE, CONTEXT, SAMPLE, INIT, EVALUATE, NEXTAFTER,          \
                       CUTOFFS, RELATIVE)                                               \
static int check_##NAME(void)                                                           \
{                                                                                      \
    CONTEXT context = {0};                                                              \
    SAMPLE sample = {0};                                                                \
    if (INIT(NULL) != BBTC_STATUS_INVALID_ARGUMENT                                      \
        || EVALUATE(NULL, (TYPE)0, &sample) != BBTC_STATUS_INVALID_ARGUMENT              \
        || EVALUATE(&context, (TYPE)0, NULL) != BBTC_STATUS_INVALID_ARGUMENT             \
        || EVALUATE(&context, (TYPE)0, &sample) != BBTC_STATUS_INVALID_ARGUMENT)         \
        return report_failure(#NAME, 1);                                                                       \
    if (INIT(&context) != BBTC_STATUS_SUCCESS || context.ready == 0U)                    \
        return report_failure(#NAME, 2);                                                                       \
    const TYPE* const expected_cutoffs = CUTOFFS;                                       \
    for (size_t i = 0; i < 6U; ++i)                                                      \
    {                                                                                   \
        if (context.layer_cutoff_geometric_m[i] != expected_cutoffs[i]                   \
            || (i > 0U && context.layer_cutoff_geometric_m[i]                            \
                               <= context.layer_cutoff_geometric_m[i - 1U]))             \
            return report_failure(#NAME, 3);                                                                   \
        SAMPLE below = {0}, above = {0};                                                \
        const TYPE predecessor = NEXTAFTER(expected_cutoffs[i], -(TYPE)INFINITY);         \
        if (EVALUATE(&context, predecessor, &below) != BBTC_STATUS_SUCCESS               \
            || EVALUATE(&context, expected_cutoffs[i], &above) != BBTC_STATUS_SUCCESS)    \
            return report_failure(#NAME, 4);                                                                   \
        if (!approximate((long double)below.absolute_pressure_pa,                        \
                         (long double)above.absolute_pressure_pa, 1.0e-5L))              \
            return report_failure(#NAME, 5);                                                                   \
    }                                                                                   \
    if (EVALUATE(&context, (TYPE)0, &sample) != BBTC_STATUS_SUCCESS                       \
        || !approximate((long double)sample.temperature_k, 288.15L, RELATIVE)            \
        || !approximate((long double)sample.absolute_pressure_pa, 101'325.0L, RELATIVE)   \
        || !approximate((long double)sample.air_density_kg_per_m3, 1.225L, 1.0e-3L)     \
        || !approximate((long double)sample.speed_of_sound_m_per_s, 340.294L, 1.0e-4L)) \
        return report_failure(#NAME, 6);                                                                       \
    if (EVALUATE(&context, -(TYPE)0, &sample) != BBTC_STATUS_SUCCESS)                    \
        return report_failure(#NAME, 7);                                                                       \
    if (EVALUATE(&context, (TYPE)86'000, &sample) != BBTC_STATUS_SUCCESS                   \
        || !approximate((long double)sample.temperature_k, 186.86720408279L, RELATIVE)  \
        || !approximate((long double)sample.absolute_pressure_pa, .373380461831058L,     \
                        RELATIVE)                                                       \
        || !approximate((long double)sample.air_density_kg_per_m3,                       \
                        6.95782378133248e-6L, RELATIVE))                                \
        return report_failure(#NAME, 8);                                                                       \
    if (EVALUATE(&context, (TYPE)NAN, &sample) != BBTC_STATUS_NAN_INPUT                   \
        || EVALUATE(&context, (TYPE)INFINITY, &sample) != BBTC_STATUS_NONFINITE_INPUT     \
        || EVALUATE(&context, NEXTAFTER((TYPE)0, -(TYPE)INFINITY), &sample)                \
               != BBTC_STATUS_OUTSIDE_DOMAIN                                            \
        || EVALUATE(&context, NEXTAFTER((TYPE)86'000, (TYPE)INFINITY), &sample)             \
               != BBTC_STATUS_OUTSIDE_DOMAIN)                                           \
        return report_failure(#NAME, 9);                                                                       \
    if (sample.temperature_k != (TYPE)0 || signbit(sample.temperature_k)                 \
        || sample.absolute_pressure_pa != (TYPE)0 || signbit(sample.absolute_pressure_pa)\
        || sample.air_density_kg_per_m3 != (TYPE)0 || signbit(sample.air_density_kg_per_m3)\
        || sample.speed_of_sound_m_per_s != (TYPE)0                                     \
        || signbit(sample.speed_of_sound_m_per_s))                                      \
        return report_failure(#NAME, 10);                                                                      \
    if (fesetround(FE_UPWARD) != 0)                                                      \
        return report_failure(#NAME, 11);                                                                      \
    const bbtc_status_e mode_result = EVALUATE(&context, (TYPE)1000, &sample);           \
    CONTEXT rejected = context;                                                         \
    const bbtc_status_e init_result = INIT(&rejected);                                  \
    if (fesetround(FE_TONEAREST) != 0)                                                   \
        return report_failure(#NAME, 12);                                                                      \
    if (mode_result != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                          \
        || init_result != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION || rejected.ready != 0U\
        || sample.temperature_k != (TYPE)0 || sample.absolute_pressure_pa != (TYPE)0)    \
        return report_failure(#NAME, 13);                                                                      \
    return 0;                                                                           \
}

static const float float_cutoffs[6] =
{
    0x1.58'58'8cp+13f,
    0x1.39'7c'8p+14f,
    0x1.f6'87'9ep+14f,
    0x1.71'ec'3p+15f,
    0x1.91'a8'f6p+15f,
    0x1.18'79'fap+16f
};
static const double double_cutoffs[6] =
{
    0x1.58'58'8a'eb'80'f0'cp+13,
    0x1.39'7c'7e'a6'6a'79'ep+14,
    0x1.f6'87'9c'e6'7c'2f'dp+14,
    0x1.71'ec'2f'37'bc'de'9p+15,
    0x1.91'a8'f5'91'82'f5'bp+15,
    0x1.18'79'f8'7e'23'09'ap+16
};
static const long double long_double_cutoffs[6] =
{
    0xa.c2'c4'57'5c'07'85'a0'ap+10L,
    0x9.cb'e3'f5'33'53'ce'8c'fp+11L,
    0xf.b4'3c'e7'33'e1'7e'6e'6p+11L,
    0xb.8f'61'79'bd'e6'f4'1e'7p+12L,
    0xc.8d'47'ac'8c'17'ad'76'9p+12L,
    0x8.c3'cf'c3'f1'18'4c'90'4p+13L
};

DEFINE_A1_TEST(float, float, bbtc_eb_ussa76_a1_float_t,
               bbtc_eb_atmosphere_sample_float_t,
               bbtc_eb_ussa76_a1_init_float, bbtc_eb_ussa76_a1_evaluate_float,
               nextafterf, float_cutoffs, 3.0e-6L)

DEFINE_A1_TEST(double, double, bbtc_eb_ussa76_a1_double_t,
               bbtc_eb_atmosphere_sample_double_t,
               bbtc_eb_ussa76_a1_init_double, bbtc_eb_ussa76_a1_evaluate_double,
               nextafter, double_cutoffs, 2.0e-12L)

DEFINE_A1_TEST(long_double, long double, bbtc_eb_ussa76_a1_long_double_t,
               bbtc_eb_atmosphere_sample_long_double_t,
               bbtc_eb_ussa76_a1_init_long_double, bbtc_eb_ussa76_a1_evaluate_long_double,
               nextafterl, long_double_cutoffs, 2.0e-12L)

#undef DEFINE_A1_TEST

int main(void)
{
    if (fegetround() != FE_TONEAREST)
        return EXIT_FAILURE;
    if (check_float() || check_double() || check_long_double())
        return EXIT_FAILURE;
    return EXIT_SUCCESS;
}
