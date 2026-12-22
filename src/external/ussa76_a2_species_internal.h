/**
 * @file
 * @brief Private, opt-in, species-resolved USSA76 upper-atmosphere kernel.
 *
 * @details This A2-P2 engineering interface is NOT a released BBTC API. The
 * model calculates *number densities* of the six specified neutral species
 * from the U.S. Standard Atmosphere, 1976 (NASA-TM-X-74335 / NOAA-S/T 76-1562),
 * sections 1.2.2 and 1.3.2, equations (6)-(8), (35)-(40), and tables 3, 6, 7,
 * and 9. It consumes the existing A2-P1 kinetic-temperature evaluator.
 *
 * The model assumes the reference solar conditions of USSA76, a dry atmosphere,
 * and its prescribed vertical transport and diffusive-separation coefficients.
 * It is not a local weather model, a forecast, a high-altitude aerodynamic
 * closure, or a request for a continuum sound speed.
 *
 * Array elements are ALWAYS ordered N2, O, O2, Ar, He, H. Bit i of
 * available_species_mask signifies that element i is physically *defined by
 * this model*. Hydrogen is undefined for 86 <= Z < 150 km: the numeric field
 * is positive zero as a storage placeholder, but its bit is CLEAR. This is
 * fundamentally different from a defined species whose value underflows to
 * zero; underflow to zero is treated as a numerical error, not a vacuum.
 *
 * Each evaluation starts from the source boundary state and integrates afresh;
 * it has no mutable cache, global state, allocations, or step-history contract.
 * That is slower than a precomputed profile, but makes this first candidate
 * reproducible and independent of the order in which altitudes are requested.
 */
#ifndef BBTC_EXTERNAL_USSA76_A2_SPECIES_INTERNAL_H
#define BBTC_EXTERNAL_USSA76_A2_SPECIES_INTERNAL_H

#include <bbtc/status.h>

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Number of modeled neutral species, including atomic hydrogen. */
#define BBTC_EB_A2_SPECIES_COUNT 6u

/** @brief Stable indices for internal A2-P2 results (not a released ABI). */
#define BBTC_EB_A2_SPECIES_N2 0u
#define BBTC_EB_A2_SPECIES_O  1u
#define BBTC_EB_A2_SPECIES_O2 2u
#define BBTC_EB_A2_SPECIES_AR 3u
#define BBTC_EB_A2_SPECIES_HE 4u
#define BBTC_EB_A2_SPECIES_H  5u

/** @brief Native-float result containing number densities in particles/m^3. */
typedef struct bbtc_eb_ussa76_a2_species_float_t
{
    float number_density_per_m3[BBTC_EB_A2_SPECIES_COUNT];
    uint32_t available_species_mask;
}
bbtc_eb_ussa76_a2_species_float_t;

/** @brief Native-double counterpart of the native-float result. */
typedef struct bbtc_eb_ussa76_a2_species_double_t
{
    double number_density_per_m3[BBTC_EB_A2_SPECIES_COUNT];
    uint32_t available_species_mask;
}
bbtc_eb_ussa76_a2_species_double_t;

/** @brief Native-long-double counterpart of the native-float result. */
typedef struct bbtc_eb_ussa76_a2_species_long_double_t
{
    long double number_density_per_m3[BBTC_EB_A2_SPECIES_COUNT];
    uint32_t available_species_mask;
}
bbtc_eb_ussa76_a2_species_long_double_t;

/**
 * @brief Evaluate species number densities at a geometric altitude.
 *
 * @param geometric_altitude_m Native-float geometric altitude in metres,
 *        inclusive [86'000, 1'000'000]; NOT geopotential or arbitrary world Y.
 * @param out_species Required writable, nonoverlapping output. All fields are
 *        exact positive zero and the availability mask is zero on any failure.
 * @return INVALID_ARGUMENT for null output; NAN_INPUT for NaN; NONFINITE_INPUT
 *         for infinity; OUTSIDE_DOMAIN for finite out-of-range altitude;
 *         UNSUPPORTED_MODEL_OR_OPTION for an unsupported ABI or rounding mode;
 *         NUMERICAL_FAILURE if integration or representability fails;
 *         SUCCESS otherwise. The ordering matches A2-P1.
 *
 * @pre The current thread retains FE_TONEAREST throughout evaluation, and
 *      floating exceptions are not trapped by the embedding application.
 * @note Evaluation is reentrant; it uses only native float arithmetic. It may
 *       set floating-point exception flags and does not restore their state.
 * @warning This is a fixed-step, fourth-order Runge-Kutta *candidate* using
 *          at most 100 m per integration step, not a certified numerical error
 *          bound. Source discontinuities are explicit step boundaries.
 */
bbtc_status_e bbtc_eb_ussa76_a2_species_float(
    float geometric_altitude_m,
    bbtc_eb_ussa76_a2_species_float_t* out_species
);

/** @brief Native-double equivalent with identical units and error semantics. */
bbtc_status_e bbtc_eb_ussa76_a2_species_double(
    double geometric_altitude_m,
    bbtc_eb_ussa76_a2_species_double_t* out_species
);

/** @brief Native-long-double equivalent with identical units and error semantics. */
bbtc_status_e bbtc_eb_ussa76_a2_species_long_double(
    long double geometric_altitude_m,
    bbtc_eb_ussa76_a2_species_long_double_t* out_species
);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_USSA76_A2_SPECIES_INTERNAL_H */
