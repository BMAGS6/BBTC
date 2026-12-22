/**
 * @file
 * @brief Opt-in USSA76 upper-atmosphere, neutral-species result candidate.
 *
 * @details Combines the independent A2-P1 kinetic-temperature evaluator with
 * A2-P2 species-resolved number densities at the *same geometric altitude*.
 * This API candidate is deliberately separate from the EB5.1 four-field
 * atmosphere sample: the upper-atmosphere result is not a continuum-flow
 * closure, and its temperature and densities do NOT justify inventing a
 * speed of sound. No aerodynamic force, wind, world-coordinate mapping,
 * geodetic transformation, time dependence, or weather is implied.
 *
 * U.S. Standard Atmosphere, 1976 (NASA-TM-X-74335 / NOAA-S/T 76-1562),
 * upper region 86 to 1000 km, reference solar conditions. The implementation
 * is a source-based numerical *candidate*, not a released public ABI or
 * a claim that the fixed-step A2-P2 integrator has global error bounds.
 *
 * Builds only when BBTC_ENABLE_USSA76_A2_RESULT is ON, which also requires
 * BBTC_ENABLE_USSA76_A2_SPECIES and BBTC_ENABLE_USSA76_A2_TEMPERATURE.
 * The build publishes BBTC_HAS_USSA76_A2_RESULT=1 only in that configuration.
 * All three native precision families are independent: float input never
 * passes through double, and long double is never narrowed to double.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_USSA76_A2_H
#define BBTC_EXTERNAL_BALLISTICS_USSA76_A2_H

#include <bbtc/status.h>

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Fixed population ordering, used by every A2 result family. */
#define BBTC_EB_USSA76_A2_SPECIES_COUNT 6u

/** @brief Species index constants; numeric ordering is part of this candidate. */
#define BBTC_EB_USSA76_A2_N2 0u /**< Molecular nitrogen, N2. */
#define BBTC_EB_USSA76_A2_O  1u /**< Atomic oxygen, O. */
#define BBTC_EB_USSA76_A2_O2 2u /**< Molecular oxygen, O2. */
#define BBTC_EB_USSA76_A2_AR 3u /**< Argon, Ar. */
#define BBTC_EB_USSA76_A2_HE 4u /**< Helium, He. */
#define BBTC_EB_USSA76_A2_H  5u /**< Atomic hydrogen, H. */

/**
 * @brief Native-float full result, with explicitly masked species availability.
 *
 * @details For any SUCCESS, slots 0-4 are available and strictly positive.
 * Slot 5 is available only for altitudes >= 150 km (including exactly 150 km).
 * Below that altitude its value is +0 solely as an *undefined placeholder*:
 * clearing its availability bit does not claim a physical zero population.
 * A numerically unrepresentable defined population causes
 * BBTC_STATUS_NUMERICAL_FAILURE, rather than a successful sample with an
 * apparently empty or physically evacuated species.
 *
 * The total number density sums *available* populations (particles/m^3).
 * Total mass density is the sum of n_i * M_i / N_A (kg/m^3), where M_i are
 * the source-defined molar masses in kg/mol and N_A is the corresponding
 * USSA76 Avogadro constant in mol^-1. These are neutral-species totals,
 * not a substitute for pressure or a kinetic-theory transport model.
 * In native floating arithmetic, extremely small contributions can be lost
 * when added to much larger ones; no exact-sum guarantee is claimed.
 *
 * The result is independent of query history, owns all of its data, and
 * requires no allocation or cleanup. It does not borrow an A1 context.
 */
typedef struct bbtc_eb_ussa76_a2_sample_float_t
{
    /** N2, O, O2, Ar, He, H number densities in particles/m^3. */
    float number_density_per_m3[BBTC_EB_USSA76_A2_SPECIES_COUNT];

    /** Source-defined *kinetic* temperature in kelvins, not molecular T_m. */
    float kinetic_temperature_k;

    /** Sum of the available neutral-species number densities, particles/m^3. */
    float total_number_density_per_m3;

    /** Sum of available neutral species masses, in kg/m^3. */
    float total_mass_density_kg_per_m3;

    /** Bit i set iff number_density_per_m3[i] is defined and representable. */
    uint32_t available_species_mask;
} bbtc_eb_ussa76_a2_sample_float_t;

/** @brief Native-double equivalent, retaining the native input precision. */
typedef struct bbtc_eb_ussa76_a2_sample_double_t
{
    /** Species values and ordering have precisely the float result semantics. */
    double number_density_per_m3[BBTC_EB_USSA76_A2_SPECIES_COUNT];
    double kinetic_temperature_k;
    double total_number_density_per_m3;
    double total_mass_density_kg_per_m3;
    uint32_t available_species_mask;
} bbtc_eb_ussa76_a2_sample_double_t;

/** @brief Native-long-double equivalent; no double-precision intermediate. */
typedef struct bbtc_eb_ussa76_a2_sample_long_double_t
{
    /** Species values and ordering have precisely the float result semantics. */
    long double number_density_per_m3[BBTC_EB_USSA76_A2_SPECIES_COUNT];
    long double kinetic_temperature_k;
    long double total_number_density_per_m3;
    long double total_mass_density_kg_per_m3;
    uint32_t available_species_mask;
} bbtc_eb_ussa76_a2_sample_long_double_t;

/**
 * @brief Evaluate the complete A2 candidate at one geometric altitude.
 *
 * @param geometric_altitude_m Geometric altitude in metres relative to the
 *        USSA76 reference surface, inclusive [86'000, 1'000'000]. This is
 *        neither geopotential height nor an application-specific world Y.
 * @param out_sample Required writable, nonaliasing result. All numeric
 *        members are exact +0 and its availability mask is zero on failure.
 * @return SUCCESS, or INVALID_ARGUMENT for null output, NAN_INPUT for NaN,
 *         NONFINITE_INPUT for infinity, OUTSIDE_DOMAIN for finite altitude
 *         outside the interval, UNSUPPORTED_MODEL_OR_OPTION for an unsupported
 *         native ABI / floating-rounding mode, and NUMERICAL_FAILURE for an
 *         unrepresentable species, failed integration, or invalid derived sum.
 *         Internal dependency statuses propagate unchanged.
 *
 * @pre FE_TONEAREST is maintained by the calling thread for the entire call;
 *      the host must not trap floating exceptions during this evaluation.
 * @note No heap, shared mutable state, caching, or implicit fallback exists.
 *       Calls are reentrant on the initially supported Linux x86-64 ABI.
 *       Floating-point exception flags may be raised and are not restored.
 * @warning Positive density does not prove a continuum aerodynamic regime;
 *          computing flow applicability requires further physical inputs.
 */
bbtc_status_e bbtc_eb_ussa76_a2_evaluate_float(
    float geometric_altitude_m,
    bbtc_eb_ussa76_a2_sample_float_t* out_sample
);

/** @brief Native-double evaluator; contract identical to the float evaluator. */
bbtc_status_e bbtc_eb_ussa76_a2_evaluate_double(
    double geometric_altitude_m,
    bbtc_eb_ussa76_a2_sample_double_t* out_sample
);

/** @brief Native-long-double evaluator; contract identical to the float evaluator. */
bbtc_status_e bbtc_eb_ussa76_a2_evaluate_long_double(
    long double geometric_altitude_m,
    bbtc_eb_ussa76_a2_sample_long_double_t* out_sample
);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_USSA76_A2_H */
