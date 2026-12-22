/**
 * @file
 * @brief A2-P2 neutral-species source-checkpoint, contract and failure tests.
 *
 * @details Published USSA76 Table 14 values are independent witnesses for
 * four selected altitudes. They have only five or six significant digits and
 * some source assumptions are rounded, so these are tolerance-based checks,
 * NOT proof of a global integration error bound. All three floating families
 * receive native altitude arguments and native outputs; only comparisons
 * convert to long double, without modifying the implementation under test.
 */
#include "external/ussa76_a2_species_internal.h"

#include <fenv.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int fail(const char* family, int step)
{
    fprintf(stderr, "A2-P2 %s: check %d failed\n", family, step);
    return step;
}

static bool near(long double got, long double expected, long double rel)
{
    return isfinite(got) && fabsl(got - expected) <= fabsl(expected) * rel;
}

static const long double published[4][6] =
{
    /* USSA76 Part 2, Table 14; order N2, O, O2, Ar, He, H. */
    {1.12979e20L, 8.60000e16L, 3.03090e19L, 1.35140e18L, 7.58173e14L, 0.0L},
    {3.7258e17L, 9.2741e16L, 4.3950e16L, 1.3661e15L, 3.8879e13L, 0.0L},
    {3.1240e16L, 1.7800e16L, 2.7500e15L, 5.0000e13L, 2.1058e13L, 3.7544e11L},
    {1.0865e12L, 4.1633e13L, 2.3676e10L, 2.6583e7L, 3.9479e12L, 8.4488e10L}
};

#define DEFINE_SPECIES_TEST(FAMILY, TYPE, RESULT, FUNCTION, NEXTAFTER)                  \
static int check_##FAMILY(void)                                                       \
{                                                                                     \
    RESULT result = {0};                                                              \
    if (FUNCTION((TYPE)86'000, NULL) != BBTC_STATUS_INVALID_ARGUMENT)                  \
        return fail(#FAMILY, 1);                                                       \
    const TYPE endpoints[] = {(TYPE)86'000, (TYPE)120'000,                            \
                              (TYPE)150'000, (TYPE)450'000};                          \
    for (size_t j = 0u; j < 4u; ++j)                                                   \
    {                                                                                 \
        if (FUNCTION(endpoints[j], &result) != BBTC_STATUS_SUCCESS)                    \
            return fail(#FAMILY, 2);                                                   \
        const uint32_t expected_mask = j < 2u ? 0x1fu : 0x3fu;                          \
        if (result.available_species_mask != expected_mask)                           \
            return fail(#FAMILY, 3);                                                   \
        for (size_t i = 0u; i < BBTC_EB_A2_SPECIES_COUNT; ++i)                          \
        {                                                                             \
            if (i == BBTC_EB_A2_SPECIES_H && j < 2u)                                    \
            {                                                                         \
                if (result.number_density_per_m3[i] != (TYPE)0                        \
                    || signbit(result.number_density_per_m3[i]))                       \
                    return fail(#FAMILY, 4);                                           \
            }                                                                         \
            else if (!near((long double)result.number_density_per_m3[i],               \
                           published[j][i], 0.006L))                                  \
                return fail(#FAMILY, 5);                                               \
        }                                                                             \
    }                                                                                 \
    /* The hydrogen reference datum is EXACTLY at 500 km by definition. */            \
    if (FUNCTION((TYPE)500'000, &result) != BBTC_STATUS_SUCCESS                        \
        || result.available_species_mask != 0x3fu                                     \
        || !near((long double)result.number_density_per_m3[BBTC_EB_A2_SPECIES_H],      \
                 8.0e10L, 1.0e-6L))                                                    \
        return fail(#FAMILY, 6);                                                       \
    if (FUNCTION((TYPE)1'000'000, &result) != BBTC_STATUS_SUCCESS)                     \
        return fail(#FAMILY, 7);                                                       \
    for (size_t i = 0u; i < BBTC_EB_A2_SPECIES_COUNT; ++i)                              \
        if (!isfinite(result.number_density_per_m3[i])                                \
            || !(result.number_density_per_m3[i] > (TYPE)0))                           \
            return fail(#FAMILY, 8);                                                   \
    /* The lower boundary of H's domain is inclusive, its predecessor is not. */       \
    if (FUNCTION(NEXTAFTER((TYPE)150'000, (TYPE)-INFINITY), &result)                     \
            != BBTC_STATUS_SUCCESS                                                     \
        || result.available_species_mask != 0x1fu                                     \
        || FUNCTION((TYPE)150'000, &result) != BBTC_STATUS_SUCCESS                     \
        || result.available_species_mask != 0x3fu)                                    \
        return fail(#FAMILY, 9);                                                       \
    /* A nonmonotonic query order must not depend on prior queries. */                 \
    RESULT remembered = result;                                                        \
    if (FUNCTION((TYPE)91'000, &result) != BBTC_STATUS_SUCCESS                         \
        || FUNCTION((TYPE)150'000, &result) != BBTC_STATUS_SUCCESS)                    \
        return fail(#FAMILY, 10);                                                      \
    for (size_t i = 0u; i < BBTC_EB_A2_SPECIES_COUNT; ++i)                              \
        if (result.number_density_per_m3[i] != remembered.number_density_per_m3[i])     \
            return fail(#FAMILY, 11);                                                  \
    if (FUNCTION((TYPE)NAN, &result) != BBTC_STATUS_NAN_INPUT                          \
        || FUNCTION((TYPE)INFINITY, &result) != BBTC_STATUS_NONFINITE_INPUT             \
        || FUNCTION(NEXTAFTER((TYPE)86'000, (TYPE)-INFINITY), &result)                    \
               != BBTC_STATUS_OUTSIDE_DOMAIN                                          \
        || FUNCTION(NEXTAFTER((TYPE)1'000'000, (TYPE)INFINITY), &result)                  \
               != BBTC_STATUS_OUTSIDE_DOMAIN)                                         \
        return fail(#FAMILY, 12);                                                      \
    if (result.available_species_mask != 0u)                                          \
        return fail(#FAMILY, 13);                                                      \
    for (size_t i = 0u; i < BBTC_EB_A2_SPECIES_COUNT; ++i)                              \
        if (result.number_density_per_m3[i] != (TYPE)0                                 \
            || signbit(result.number_density_per_m3[i]))                              \
            return fail(#FAMILY, 14);                                                  \
    if (fesetround(FE_UPWARD) != 0)                                                    \
        return fail(#FAMILY, 15);                                                      \
    const bbtc_status_e rounding = FUNCTION((TYPE)120'000, &result);                   \
    if (fesetround(FE_TONEAREST) != 0)                                                 \
        return fail(#FAMILY, 16);                                                      \
    if (rounding != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                            \
        || result.available_species_mask != 0u)                                       \
        return fail(#FAMILY, 17);                                                      \
    for (size_t i = 0u; i < BBTC_EB_A2_SPECIES_COUNT; ++i)                              \
        if (result.number_density_per_m3[i] != (TYPE)0                                 \
            || signbit(result.number_density_per_m3[i]))                              \
            return fail(#FAMILY, 18);                                                  \
    return 0;                                                                         \
}

DEFINE_SPECIES_TEST(float, float, bbtc_eb_ussa76_a2_species_float_t,
                    bbtc_eb_ussa76_a2_species_float, nextafterf)
DEFINE_SPECIES_TEST(double, double, bbtc_eb_ussa76_a2_species_double_t,
                    bbtc_eb_ussa76_a2_species_double, nextafter)
DEFINE_SPECIES_TEST(long_double, long double,
                    bbtc_eb_ussa76_a2_species_long_double_t,
                    bbtc_eb_ussa76_a2_species_long_double, nextafterl)
#undef DEFINE_SPECIES_TEST

int main(void)
{
    if (fegetround() != FE_TONEAREST)
        return EXIT_FAILURE;
    if (check_float() || check_double() || check_long_double())
        return EXIT_FAILURE;
    return EXIT_SUCCESS;
}
