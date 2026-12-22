/**
 * @file
 * @brief Opt-in direct A1/A2 geometric-altitude dispatch contract regression.
 *
 * @details Covers every native floating family independently, including
 * the exact A1-owned 86-km cutoff and its next representable successor.
 * Identity comparisons against the already-tested source evaluators are
 * intentional: the dispatcher must not blend, transform, or recompute them.
 * Physically meaningful sample validation remains in the separate A1 and A2
 * suites. This test instead checks selection, ownership, classification,
 * propagation, and complete positive-zero failure/inactive-record semantics.
 */
#include <bbtc/external_ballistics/ussa76_dispatch.h>

#include <fenv.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static int fail(const char* family, unsigned step)
{
    fprintf(stderr, "FAIL: direct USSA76 A1/A2 dispatch %s: check %u\n", family, step);
    return (int)step;
}

/**
 * @brief Deliberately check members, not object bytes.
 *
 * Structure padding is unspecified, and negative zero is observably
 * different from the required positive zero in the returned numeric fields.
 */
#define DEFINE_DISPATCH_TEST(FAMILY, TYPE, CONTEXT, SAMPLE, LOWER_SAMPLE, UPPER_SAMPLE,       \
                             INIT, DISPATCH, DIRECT_LOWER, DIRECT_UPPER, NEXTAFTER)          \
static int check_##FAMILY(void)                                                               \
{                                                                                            \
    CONTEXT lower_context = {0};                                                             \
    SAMPLE sample = {0};                                                                     \
    LOWER_SAMPLE lower_expected = {0};                                                       \
    UPPER_SAMPLE upper_expected = {0};                                                       \
                                                                                             \
    if (INIT(&lower_context) != BBTC_STATUS_SUCCESS)                                          \
        return fail(#FAMILY, 1);                                                             \
                                                                                             \
    /* No result destination can be null, independent of the input altitude. */             \
    if (DISPATCH(&lower_context, (TYPE)0, NULL) != BBTC_STATUS_INVALID_ARGUMENT)              \
        return fail(#FAMILY, 2);                                                             \
                                                                                             \
    /* A1's lower context is a required *borrow* only for LOWER requests. */                \
    if (DISPATCH(NULL, (TYPE)0, &sample) != BBTC_STATUS_INVALID_ARGUMENT                      \
        || sample.region != BBTC_EB_USSA76_REGION_NONE)                                     \
        return fail(#FAMILY, 3);                                                             \
                                                                                             \
    if (DISPATCH(&lower_context, (TYPE)0, &sample) != BBTC_STATUS_SUCCESS                     \
        || sample.region != BBTC_EB_USSA76_REGION_LOWER                                     \
        || DIRECT_LOWER(&lower_context, (TYPE)0, &lower_expected) != BBTC_STATUS_SUCCESS)     \
        return fail(#FAMILY, 4);                                                             \
    if (sample.lower.temperature_k != lower_expected.temperature_k                           \
        || sample.lower.absolute_pressure_pa != lower_expected.absolute_pressure_pa          \
        || sample.lower.air_density_kg_per_m3 != lower_expected.air_density_kg_per_m3          \
        || sample.lower.speed_of_sound_m_per_s != lower_expected.speed_of_sound_m_per_s)     \
        return fail(#FAMILY, 5);                                                             \
                                                                                             \
    /* The inactive UPPER record is not an upper-atmosphere calculation. */                  \
    if (sample.upper.kinetic_temperature_k != (TYPE)0                                        \
        || signbit(sample.upper.kinetic_temperature_k)                                       \
        || sample.upper.total_number_density_per_m3 != (TYPE)0                              \
        || signbit(sample.upper.total_number_density_per_m3)                                \
        || sample.upper.total_mass_density_kg_per_m3 != (TYPE)0                              \
        || signbit(sample.upper.total_mass_density_kg_per_m3)                               \
        || sample.upper.available_species_mask != 0u)                                       \
        return fail(#FAMILY, 6);                                                             \
    for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i)                          \
        if (sample.upper.number_density_per_m3[i] != (TYPE)0                                \
            || signbit(sample.upper.number_density_per_m3[i]))                              \
            return fail(#FAMILY, 7);                                                         \
                                                                                             \
    /* A1 owns 86 km inclusively. A2 can be queried directly there, but the                \
     * dispatcher does NOT silently pick it or enforce synthetic equality. */              \
    if (DISPATCH(&lower_context, (TYPE)86'000, &sample) != BBTC_STATUS_SUCCESS               \
        || sample.region != BBTC_EB_USSA76_REGION_LOWER                                     \
        || DIRECT_LOWER(&lower_context, (TYPE)86'000, &lower_expected)                       \
               != BBTC_STATUS_SUCCESS                                                       \
        || sample.lower.temperature_k != lower_expected.temperature_k                       \
        || sample.lower.absolute_pressure_pa != lower_expected.absolute_pressure_pa          \
        || sample.lower.air_density_kg_per_m3 != lower_expected.air_density_kg_per_m3          \
        || sample.lower.speed_of_sound_m_per_s != lower_expected.speed_of_sound_m_per_s)     \
        return fail(#FAMILY, 8);                                                             \
                                                                                             \
    /* The strict native successor belongs to A2, never a rounded A1 value. */             \
    const TYPE first_upper = NEXTAFTER((TYPE)86'000, (TYPE)INFINITY);                         \
    if (!(first_upper > (TYPE)86'000)                                                         \
        || DISPATCH(NULL, first_upper, &sample) != BBTC_STATUS_SUCCESS                       \
        || sample.region != BBTC_EB_USSA76_REGION_UPPER                                     \
        || DIRECT_UPPER(first_upper, &upper_expected) != BBTC_STATUS_SUCCESS)                \
        return fail(#FAMILY, 9);                                                             \
    if (sample.upper.kinetic_temperature_k != upper_expected.kinetic_temperature_k           \
        || sample.upper.total_number_density_per_m3                                         \
               != upper_expected.total_number_density_per_m3                                \
        || sample.upper.total_mass_density_kg_per_m3                                        \
               != upper_expected.total_mass_density_kg_per_m3                               \
        || sample.upper.available_species_mask != UINT32_C(0x1f))                          \
        return fail(#FAMILY, 10);                                                            \
    for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i)                          \
        if (sample.upper.number_density_per_m3[i] != upper_expected.number_density_per_m3[i])\
            return fail(#FAMILY, 11);                                                        \
                                                                                             \
    /* The inactive LOWER record never contains a fabricated continuum result. */          \
    if (sample.lower.temperature_k != (TYPE)0 || signbit(sample.lower.temperature_k)         \
        || sample.lower.absolute_pressure_pa != (TYPE)0                                    \
        || signbit(sample.lower.absolute_pressure_pa)                                        \
        || sample.lower.air_density_kg_per_m3 != (TYPE)0                                    \
        || signbit(sample.lower.air_density_kg_per_m3)                                       \
        || sample.lower.speed_of_sound_m_per_s != (TYPE)0                                   \
        || signbit(sample.lower.speed_of_sound_m_per_s))                                    \
        return fail(#FAMILY, 12);                                                            \
                                                                                             \
    /* At 150 km atomic H is defined; below 150 km it is unavailable. */                   \
    if (DISPATCH(NULL, NEXTAFTER((TYPE)150'000, (TYPE)-INFINITY), &sample)                    \
            != BBTC_STATUS_SUCCESS                                                          \
        || sample.region != BBTC_EB_USSA76_REGION_UPPER                                     \
        || sample.upper.available_species_mask != UINT32_C(0x1f)                           \
        || DISPATCH(NULL, (TYPE)150'000, &sample) != BBTC_STATUS_SUCCESS                     \
        || sample.region != BBTC_EB_USSA76_REGION_UPPER                                     \
        || sample.upper.available_species_mask != UINT32_C(0x3f))                          \
        return fail(#FAMILY, 13);                                                            \
                                                                                             \
    if (DISPATCH(NULL, (TYPE)1'000'000, &sample) != BBTC_STATUS_SUCCESS                     \
        || sample.region != BBTC_EB_USSA76_REGION_UPPER                                     \
        || !(sample.upper.total_mass_density_kg_per_m3 > (TYPE)0))                          \
        return fail(#FAMILY, 14);                                                            \
                                                                                             \
    /* Every classified error must transactionally clear BOTH result records. */           \
    const TYPE bad_altitudes[5] = { (TYPE)NAN, (TYPE)INFINITY, (TYPE)-INFINITY,               \
        NEXTAFTER((TYPE)0, (TYPE)-INFINITY),                                                 \
        NEXTAFTER((TYPE)1'000'000, (TYPE)INFINITY) };                                        \
    const bbtc_status_e expected_errors[5] = { BBTC_STATUS_NAN_INPUT,                        \
        BBTC_STATUS_NONFINITE_INPUT, BBTC_STATUS_NONFINITE_INPUT,                            \
        BBTC_STATUS_OUTSIDE_DOMAIN, BBTC_STATUS_OUTSIDE_DOMAIN };                            \
    for (size_t j = 0u; j < 5u; ++j)                                                        \
    {                                                                                        \
        if (DISPATCH(&lower_context, bad_altitudes[j], &sample) != expected_errors[j]        \
            || sample.region != BBTC_EB_USSA76_REGION_NONE                                 \
            || sample.lower.temperature_k != (TYPE)0                                       \
            || signbit(sample.lower.temperature_k)                                          \
            || sample.lower.absolute_pressure_pa != (TYPE)0                                \
            || signbit(sample.lower.absolute_pressure_pa)                                   \
            || sample.lower.air_density_kg_per_m3 != (TYPE)0                                \
            || signbit(sample.lower.air_density_kg_per_m3)                                  \
            || sample.lower.speed_of_sound_m_per_s != (TYPE)0                               \
            || signbit(sample.lower.speed_of_sound_m_per_s)                                 \
            || sample.upper.kinetic_temperature_k != (TYPE)0                               \
            || signbit(sample.upper.kinetic_temperature_k)                                  \
            || sample.upper.total_number_density_per_m3 != (TYPE)0                         \
            || signbit(sample.upper.total_number_density_per_m3)                            \
            || sample.upper.total_mass_density_kg_per_m3 != (TYPE)0                         \
            || signbit(sample.upper.total_mass_density_kg_per_m3)                           \
            || sample.upper.available_species_mask != 0u)                                  \
            return fail(#FAMILY, 15);                                                        \
        for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i)                      \
            if (sample.upper.number_density_per_m3[i] != (TYPE)0                            \
                || signbit(sample.upper.number_density_per_m3[i]))                          \
                return fail(#FAMILY, 16);                                                    \
    }                                                                                        \
                                                                                             \
    /* Zero-initialized but uninitialized A1 contexts must not be accepted. */              \
    CONTEXT bad_context = {0};                                                              \
    if (DISPATCH(&bad_context, (TYPE)0, &sample) != BBTC_STATUS_INVALID_ARGUMENT              \
        || sample.region != BBTC_EB_USSA76_REGION_NONE)                                    \
        return fail(#FAMILY, 17);                                                            \
                                                                                             \
    /* Reject unsupported floating environment and keep destination empty. */              \
    if (fesetround(FE_UPWARD) != 0)                                                          \
        return fail(#FAMILY, 18);                                                            \
    const bbtc_status_e wrong_mode = DISPATCH(NULL, (TYPE)120'000, &sample);                 \
    if (fesetround(FE_TONEAREST) != 0)                                                       \
        return fail(#FAMILY, 19);                                                            \
    if (wrong_mode != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                               \
        || sample.region != BBTC_EB_USSA76_REGION_NONE                                     \
        || sample.upper.available_species_mask != 0u                                       \
        || sample.upper.kinetic_temperature_k != (TYPE)0                                   \
        || sample.lower.temperature_k != (TYPE)0)                                          \
        return fail(#FAMILY, 20);                                                            \
                                                                                             \
    return 0;                                                                                \
}

DEFINE_DISPATCH_TEST(float, float, bbtc_eb_ussa76_a1_float_t,
                     bbtc_eb_ussa76_dispatch_sample_float_t,
                     bbtc_eb_atmosphere_sample_float_t,
                     bbtc_eb_ussa76_a2_sample_float_t,
                     bbtc_eb_ussa76_a1_init_float,
                     bbtc_eb_ussa76_dispatch_float,
                     bbtc_eb_ussa76_a1_evaluate_float,
                     bbtc_eb_ussa76_a2_evaluate_float,
                     nextafterf)

DEFINE_DISPATCH_TEST(double, double, bbtc_eb_ussa76_a1_double_t,
                     bbtc_eb_ussa76_dispatch_sample_double_t,
                     bbtc_eb_atmosphere_sample_double_t,
                     bbtc_eb_ussa76_a2_sample_double_t,
                     bbtc_eb_ussa76_a1_init_double,
                     bbtc_eb_ussa76_dispatch_double,
                     bbtc_eb_ussa76_a1_evaluate_double,
                     bbtc_eb_ussa76_a2_evaluate_double,
                     nextafter)

DEFINE_DISPATCH_TEST(long_double, long double, bbtc_eb_ussa76_a1_long_double_t,
                     bbtc_eb_ussa76_dispatch_sample_long_double_t,
                     bbtc_eb_atmosphere_sample_long_double_t,
                     bbtc_eb_ussa76_a2_sample_long_double_t,
                     bbtc_eb_ussa76_a1_init_long_double,
                     bbtc_eb_ussa76_dispatch_long_double,
                     bbtc_eb_ussa76_a1_evaluate_long_double,
                     bbtc_eb_ussa76_a2_evaluate_long_double,
                     nextafterl)

#undef DEFINE_DISPATCH_TEST

int main(void)
{
    if (fegetround() != FE_TONEAREST)
        return EXIT_FAILURE;

    if (check_float() || check_double() || check_long_double())
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
