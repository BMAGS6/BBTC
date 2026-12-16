/**
 * @file
 * @brief EB5.1 fail-closed thermodynamic sample validation.
 *
 * A sample is an observed local value; this layer does not pretend to know
 * which equation of state produced it. Accordingly, we enforce exactly the
 * scalar constraints of sealed B4 and deliberately accept B4-compatible
 * noncanonical zero-density states. A concrete future atmosphere model can
 * specify a stronger consistency domain without silently altering B4.
 *
 * Diagnostics scan the entire sample for NaN first, for infinity second,
 * and only then for ordinary physical-domain violations. The scan ordering
 * is contractually significant: diagnostic results must not depend on the
 * position of the first offending field in a structure.
 */

#include <bbtc/external_ballistics/atmosphere_sample.h>

#include <math.h>
#include <stddef.h>

/*
 * All arithmetic and comparisons use the native SCALAR type. The private
 * template generates distinct public symbols for float/double/long double;
 * there is no conversion or call-through to another precision family.
 */
#define BBTC_EB_DEFINE_ATMOSPHERE_SAMPLE_VALIDATOR(SUFFIX, SCALAR, SAMPLE_T) \
    bbtc_status_e                                                            \
    bbtc_eb_atmosphere_sample_validate_##SUFFIX(                             \
        const SAMPLE_T* const sample                                         \
    )                                                                        \
    {                                                                        \
        if (sample == NULL)                                                  \
            return BBTC_STATUS_INVALID_ARGUMENT;                             \
                                                                             \
        const SCALAR values[] =                                              \
        {                                                                    \
            sample->temperature_k,                                           \
            sample->absolute_pressure_pa,                                    \
            sample->air_density_kg_per_m3,                                   \
            sample->speed_of_sound_m_per_s                                   \
        };                                                                   \
                                                                             \
        for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)      \
        {                                                                    \
            if (isnan(values[i]))                                            \
                return BBTC_STATUS_NAN_INPUT;                                \
        }                                                                    \
                                                                             \
        for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)      \
        {                                                                    \
            if (isinf(values[i]))                                            \
                return BBTC_STATUS_NONFINITE_INPUT;                          \
        }                                                                    \
                                                                             \
        if (sample->temperature_k <= (SCALAR)0                               \
            || sample->absolute_pressure_pa   < (SCALAR)0                    \
            || sample->air_density_kg_per_m3  < (SCALAR)0                    \
            || sample->speed_of_sound_m_per_s < (SCALAR)0                    \
            || (sample->air_density_kg_per_m3 > (SCALAR)0                    \
                && sample->speed_of_sound_m_per_s == (SCALAR)0))             \
        {                                                                    \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                               \
        }                                                                    \
                                                                             \
        return BBTC_STATUS_SUCCESS;                                          \
    }

BBTC_EB_DEFINE_ATMOSPHERE_SAMPLE_VALIDATOR(
    float, float, bbtc_eb_atmosphere_sample_float_t
)
BBTC_EB_DEFINE_ATMOSPHERE_SAMPLE_VALIDATOR(
    double, double, bbtc_eb_atmosphere_sample_double_t
)
BBTC_EB_DEFINE_ATMOSPHERE_SAMPLE_VALIDATOR(
    long_double, long double, bbtc_eb_atmosphere_sample_long_double_t
)

#undef BBTC_EB_DEFINE_ATMOSPHERE_SAMPLE_VALIDATOR
