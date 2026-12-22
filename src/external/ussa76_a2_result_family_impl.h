/**
 * @file
 * @brief Native-family composition of USSA76 temperature and neutral species.
 *
 * @details Internal implementation template, included by *exactly one* C23
 * translation unit per precision. The including translation unit supplies
 * A2R_TYPE, A2R_SAMPLE, A2R_SPECIES, A2R_SUFFIX, A2R_LIT(x), and the exact
 * A2R_TEMPERATURE and A2R_NUMBER_DENSITIES functions for that family.
 *
 * A2-P3 deliberately does NOT integrate a second atmosphere or introduce
 * another interpolation layer. It calls both existing source-based kernels
 * for the *same* geometric altitude; each kernel remains independently
 * testable. It then derives two sums from the resulting neutral populations:
 *
 *    n_total [m^-3] = sum_i n_i,
 *    rho [kg/m^3]  = sum_i n_i * M_i / N_A.
 *
 * M_i [kg/mol] are USSA76 Table 3 values in fixed index order. N_A is
 * 6.022169e23 mol^-1, the source model's historical constant (not silently
 * substituted with a newer SI-exact value). The hydrogen term is included
 * only if that species is physically defined at the requested altitude.
 * All floating calculations use the native type and native literals.
 *
 * This code does not calculate pressure, local thermodynamic equilibrium,
 * acoustic propagation, collision frequency, or a continuum-flow criterion.
 * It is specifically unsuitable as an automatic EB5.1 four-field atmosphere
 * provider without a separately reviewed acoustic and regime-validity model.
 */
#include <bbtc/external_ballistics/ussa76_a2.h>

#include "ussa76_a2_species_internal.h"
#include "ussa76_a2_temperature_internal.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __FAST_MATH__
#   error "USSA76 A2 result composition requires strict floating-point semantics"
#endif

#define A2R_JOIN_INNER(a, b) a##b
#define A2R_JOIN(a, b) A2R_JOIN_INNER(a, b)
#define A2R_FUNCTION A2R_JOIN(bbtc_eb_ussa76_a2_evaluate_, A2R_SUFFIX)

/**
 * @brief Assemble a transactional, individually representable A2 sample.
 *
 * @details Output is cleared *before* either component is called. Both
 * components themselves use zero-on-error semantics; a failure anywhere in
 * composition therefore never exposes a partial sample or an old mask.
 *
 * A2-P2 currently returns success only if each *defined* population is
 * positive and representable. This adapter repeats those checks as a contract
 * boundary, independently verifies the exact availability mask, and checks
 * that the native derived totals remain finite and strictly positive.
 * Defining an unavailable hydrogen population as an actual zero would be a
 * scientific modeling error: the output retains the separate availability bit.
 *
 * The sum is direct, not Kahan-compensated. Its terms are positive and the
 * total is physically dominated by the largest species. A2-P2 supplies only
 * approximate numerical profiles, so this function promises representable
 * results, NOT a universal relative error bound on a floating summation.
 */
bbtc_status_e A2R_FUNCTION(A2R_TYPE geometric_altitude_m, A2R_SAMPLE* out_sample)
{
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_sample = (A2R_SAMPLE){0};

    A2R_TYPE temperature_k = A2R_LIT(0.0);
    bbtc_status_e status = A2R_TEMPERATURE(geometric_altitude_m, &temperature_k);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    A2R_SPECIES species = {0};
    status = A2R_NUMBER_DENSITIES(geometric_altitude_m, &species);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    /* Nonhydrogen species are defined throughout [86, 1000] km; hydrogen
     * begins at exactly 150 km. Never silently accept a mask suggesting
     * otherwise, even if an internal kernel changes in a future revision. */
    const uint32_t required_mask = geometric_altitude_m < A2R_LIT(150'000.0)
                                   ? UINT32_C(0x1f) : UINT32_C(0x3f);

    if (species.available_species_mask != required_mask)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    /* The Table 3 masses are in kg/mol and all belong to *neutral* gases.
     * Atomic and molecular oxygen have different molar masses; they must not
     * accidentally be counted as the same population. Atomic hydrogen has
     * its own much smaller molar mass and a restricted source-defined domain. */
    static const A2R_TYPE molar_mass_kg_per_mol[BBTC_EB_USSA76_A2_SPECIES_COUNT] =
    {
        A2R_LIT(0.0280134),  /* N2 */
        A2R_LIT(0.01599939), /* O  */
        A2R_LIT(0.0319988),  /* O2 */
        A2R_LIT(0.039948),   /* Ar */
        A2R_LIT(0.0040026),  /* He */
        A2R_LIT(0.00100797)  /* H  */
    };
    const A2R_TYPE avogadro_per_mol = A2R_LIT(6.022169e23);

    A2R_SAMPLE candidate = {0};
    candidate.kinetic_temperature_k = temperature_k;
    candidate.available_species_mask = required_mask;

    for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i)
    {
        const A2R_TYPE value = species.number_density_per_m3[i];
        const bool available = (required_mask & (UINT32_C(1) << i)) != 0u;

        if (!available)
        {
            /* A2-P2 promises exact positive zero for unavailable H. It is
             * an undefined-value *placeholder*, not physical vacuum. */
            if (value != A2R_LIT(0.0) || signbit(value))
                return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
            continue;
        }

        if (!isfinite(value) || !(value > A2R_LIT(0.0)))
            return BBTC_STATUS_NUMERICAL_FAILURE;

        candidate.number_density_per_m3[i] = value;
        candidate.total_number_density_per_m3 += value;

        /* Divide molar mass by the Avogadro constant before multiplying the
         * possibly huge population. Avoid ever forming n_i * N_A; it could
         * overflow float. This factor remains nonzero in all three native
         * families on the initial ABI. */
        const A2R_TYPE particle_mass_kg = molar_mass_kg_per_mol[i] / avogadro_per_mol;
        if (!(particle_mass_kg > A2R_LIT(0.0)))
            return BBTC_STATUS_NUMERICAL_FAILURE;

        candidate.total_mass_density_kg_per_m3 += value * particle_mass_kg;
    }

    if (!isfinite(candidate.kinetic_temperature_k)
        || !(candidate.kinetic_temperature_k > A2R_LIT(0.0))
        || !isfinite(candidate.total_number_density_per_m3)
        || !(candidate.total_number_density_per_m3 > A2R_LIT(0.0))
        || !isfinite(candidate.total_mass_density_kg_per_m3)
        || !(candidate.total_mass_density_kg_per_m3 > A2R_LIT(0.0)))
    {
        return BBTC_STATUS_NUMERICAL_FAILURE;
    }

    *out_sample = candidate;
    return BBTC_STATUS_SUCCESS;
}

#undef A2R_FUNCTION
#undef A2R_JOIN
#undef A2R_JOIN_INNER
