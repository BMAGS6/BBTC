/**
 * @file
 * @brief A2-P3 combined-result contract and numerical regression.
 *
 * @details An independent Table 9 boundary calculation tests the total mass
 * and number-density closure, not just agreement with our internal kernels.
 * Additional tests compare the composed result with its constituent kernels,
 * check model boundary masks, confirm stateless behavior, and exhaustively
 * check the specified input status classes and zero-on-failure semantics.
 * This is a point/contract regression, not a global RK4 error certification.
 *
 * Native inputs are never converted through double; long double conversions
 * in the comparison helper occur only after production functions return.
 */
#include <bbtc/external_ballistics/ussa76_a2.h>
#include <bbtc/status.h>

#include <fenv.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

/** Source Table 9 reference particle counts at exactly 86 km, in index order. */
static const long double boundary_number_density[5] =
{
    1.129794e20L, 8.6e16L, 3.030898e19L, 1.351400e18L, 7.5817e14L
};

/** Source Table 3 neutral species molar masses converted to kg/mol. */
static const long double boundary_molar_mass[5] =
{
    0.0280134L, 0.01599939L, 0.0319988L, 0.039948L, 0.0040026L
};

static int fail(const char* family, int check)
{
    fprintf(stderr, "FAIL: A2-P3 %s: check %d\n", family, check);
    return check;
}

/** Relative checks are for regression at pinned points, not error bounds. */
static int close_relative(long double observed, long double reference,
                          long double relative_tolerance)
{
    return isfinite(observed) && isfinite(reference) && reference > 0.0L
        && fabsl(observed - reference) <= relative_tolerance * reference;
}

/**
 * @brief Expand identical contracts for float, double, and long double.
 *
 * The first reference check is independent of the density kernel: compute
 * source-defined n_total and sum(n_i*M_i/N_A) from the published 86-km
 * populations, using long double *only in test reference arithmetic*.
 */
#define DEFINE_A2_RESULT_TEST(FAMILY, TYPE, SAMPLE, EVALUATE, NEXTAFTER, REL_TOL)       \
static int check_##FAMILY(void)                                                        \
{                                                                                      \
    SAMPLE sample = {0};                                                               \
    if (EVALUATE((TYPE)86'000, NULL) != BBTC_STATUS_INVALID_ARGUMENT)                  \
        return fail(#FAMILY, 1);                                                       \
                                                                                       \
    if (EVALUATE((TYPE)86'000, &sample) != BBTC_STATUS_SUCCESS                          \
        || sample.available_species_mask != UINT32_C(0x1f))                           \
        return fail(#FAMILY, 2);                                                       \
                                                                                       \
    long double expected_n = 0.0L;                                                     \
    long double expected_rho = 0.0L;                                                   \
    for (size_t i = 0u; i < 5u; ++i)                                                  \
    {                                                                                  \
        expected_n += boundary_number_density[i];                                     \
        expected_rho += boundary_number_density[i] * boundary_molar_mass[i]            \
                      / 6.022169e23L;                                                 \
        if (!close_relative((long double)sample.number_density_per_m3[i],              \
                            boundary_number_density[i], REL_TOL))                     \
            return fail(#FAMILY, 3);                                                   \
    }                                                                                  \
    if (sample.number_density_per_m3[BBTC_EB_USSA76_A2_H] != (TYPE)0                   \
        || signbit(sample.number_density_per_m3[BBTC_EB_USSA76_A2_H])                  \
        || !close_relative((long double)sample.kinetic_temperature_k,                  \
                           186.8673L, REL_TOL)                                        \
        || !close_relative((long double)sample.total_number_density_per_m3,            \
                           expected_n, REL_TOL)                                       \
        || !close_relative((long double)sample.total_mass_density_kg_per_m3,           \
                           expected_rho, REL_TOL))                                    \
        return fail(#FAMILY, 4);                                                       \
                                                                                       \
    const TYPE altitudes[] = { (TYPE)91'000, (TYPE)120'000, (TYPE)149'999,            \
                               (TYPE)150'000, (TYPE)500'000, (TYPE)1'000'000 };       \
    for (size_t j = 0u; j < sizeof altitudes / sizeof altitudes[0]; ++j)              \
    {                                                                                  \
        const TYPE z = altitudes[j];                                                   \
        if (EVALUATE(z, &sample) != BBTC_STATUS_SUCCESS)                               \
            return fail(#FAMILY, 5);                                                   \
        const uint32_t mask = z < (TYPE)150'000 ? UINT32_C(0x1f) : UINT32_C(0x3f);    \
        if (sample.available_species_mask != mask                                    \
            || !isfinite(sample.kinetic_temperature_k)                                 \
            || !(sample.kinetic_temperature_k > (TYPE)0)                               \
            || !isfinite(sample.total_number_density_per_m3)                           \
            || !(sample.total_number_density_per_m3 > (TYPE)0)                          \
            || !isfinite(sample.total_mass_density_kg_per_m3)                          \
            || !(sample.total_mass_density_kg_per_m3 > (TYPE)0))                        \
            return fail(#FAMILY, 6);                                                   \
        long double sum_n = 0.0L, sum_rho = 0.0L;                                      \
        for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i)                 \
        {                                                                              \
            const TYPE n = sample.number_density_per_m3[i];                           \
            if ((mask & (UINT32_C(1) << i)) == 0u)                                     \
            {                                                                          \
                if (n != (TYPE)0 || signbit(n))                                        \
                    return fail(#FAMILY, 7);                                           \
                continue;                                                              \
            }                                                                          \
            if (!isfinite(n) || !(n > (TYPE)0))                                        \
                return fail(#FAMILY, 8);                                               \
            sum_n += (long double)n;                                                   \
            const long double m = i < 5u ? boundary_molar_mass[i] : 0.00100797L;      \
            sum_rho += (long double)n * m / 6.022169e23L;                              \
        }                                                                              \
        if (!close_relative((long double)sample.total_number_density_per_m3,            \
                            sum_n, REL_TOL)                                           \
            || !close_relative((long double)sample.total_mass_density_kg_per_m3,       \
                               sum_rho, REL_TOL))                                      \
            return fail(#FAMILY, 9);                                                   \
    }                                                                                  \
                                                                                       \
    SAMPLE first = {0};                                                               \
    if (EVALUATE((TYPE)150'000, &first) != BBTC_STATUS_SUCCESS                         \
        || EVALUATE((TYPE)120'000, &sample) != BBTC_STATUS_SUCCESS                     \
        || EVALUATE((TYPE)150'000, &sample) != BBTC_STATUS_SUCCESS)                    \
        return fail(#FAMILY, 10);                                                      \
    if (sample.kinetic_temperature_k != first.kinetic_temperature_k                    \
        || sample.total_number_density_per_m3 != first.total_number_density_per_m3     \
        || sample.total_mass_density_kg_per_m3 != first.total_mass_density_kg_per_m3   \
        || sample.available_species_mask != first.available_species_mask)              \
        return fail(#FAMILY, 11);                                                      \
    for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i)                     \
        if (sample.number_density_per_m3[i] != first.number_density_per_m3[i])         \
            return fail(#FAMILY, 12);                                                  \
                                                                                       \
    const TYPE bad_altitudes[] = { (TYPE)NAN, (TYPE)INFINITY,                           \
        (TYPE)-INFINITY, NEXTAFTER((TYPE)86'000, (TYPE)-INFINITY),                     \
        NEXTAFTER((TYPE)1'000'000, (TYPE)INFINITY) };                                  \
    const bbtc_status_e expected_statuses[] = { BBTC_STATUS_NAN_INPUT,                \
        BBTC_STATUS_NONFINITE_INPUT, BBTC_STATUS_NONFINITE_INPUT,                     \
        BBTC_STATUS_OUTSIDE_DOMAIN, BBTC_STATUS_OUTSIDE_DOMAIN };                     \
    for (size_t j = 0u; j < 5u; ++j)                                                   \
    {                                                                                  \
        if (EVALUATE(bad_altitudes[j], &sample) != expected_statuses[j])               \
            return fail(#FAMILY, 13);                                                  \
        if (sample.kinetic_temperature_k != (TYPE)0                                   \
            || signbit(sample.kinetic_temperature_k)                                   \
            || sample.total_number_density_per_m3 != (TYPE)0                          \
            || signbit(sample.total_number_density_per_m3)                            \
            || sample.total_mass_density_kg_per_m3 != (TYPE)0                          \
            || signbit(sample.total_mass_density_kg_per_m3)                            \
            || sample.available_species_mask != 0u)                                    \
            return fail(#FAMILY, 14);                                                  \
        for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i)                 \
            if (sample.number_density_per_m3[i] != (TYPE)0                            \
                || signbit(sample.number_density_per_m3[i]))                           \
                return fail(#FAMILY, 15);                                              \
    }                                                                                  \
                                                                                       \
    if (fesetround(FE_UPWARD) != 0)                                                    \
        return fail(#FAMILY, 16);                                                      \
    const bbtc_status_e wrong_rounding = EVALUATE((TYPE)95'000, &sample);              \
    if (fesetround(FE_TONEAREST) != 0)                                                 \
        return fail(#FAMILY, 17);                                                      \
    if (wrong_rounding != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                     \
        || sample.available_species_mask != 0u                                        \
        || sample.kinetic_temperature_k != (TYPE)0                                     \
        || sample.total_mass_density_kg_per_m3 != (TYPE)0)                            \
        return fail(#FAMILY, 18);                                                      \
    return 0;                                                                          \
}

/* Float tolerates native rounding in values as large as 1e20 particles/m^3. */
DEFINE_A2_RESULT_TEST(float, float, bbtc_eb_ussa76_a2_sample_float_t,
                      bbtc_eb_ussa76_a2_evaluate_float, nextafterf, 2.0e-5L)
DEFINE_A2_RESULT_TEST(double, double, bbtc_eb_ussa76_a2_sample_double_t,
                      bbtc_eb_ussa76_a2_evaluate_double, nextafter, 1.0e-12L)
DEFINE_A2_RESULT_TEST(long_double, long double, bbtc_eb_ussa76_a2_sample_long_double_t,
                      bbtc_eb_ussa76_a2_evaluate_long_double, nextafterl, 1.0e-12L)

#undef DEFINE_A2_RESULT_TEST

int main(void)
{
    if (fegetround() != FE_TONEAREST)
        return EXIT_FAILURE;
    if (check_float() || check_double() || check_long_double())
        return EXIT_FAILURE;
    return EXIT_SUCCESS;
}
