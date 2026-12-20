/**
 * @file
 * @brief Experimental USSA76 lower-atmosphere evaluation in native long double.
 *
 * @details
 * Scientific reference: U.S. Standard Atmosphere, 1976 (NASA-TM-X-74335;
 * NOAA-S/T-76-1562), Eqs. 18, 33a/b, 42 and 50; Tables 2, 4 and 8.
 * The pressure law uses source-derived fixed layer-base pressure states,
 * rounded once to the selected native family, instead of recursively
 * reevaluating all lower layers on every call. This candidate tests whether
 * removing per-call layer-base roundoff improves the numerical results.
 * All computations remain independent of query history.
 * The kinetic-temperature correction from the 80–86 km molecular-weight
 * table affects the output temperature only; *molecular-scale* temperature
 * governs the source's lower-model density and formal acoustic equations.
 *
 * IMPORTANT: This is a scientific *candidate*, not part of production BBTC.
 * No third-party reference implementation source was copied here.
 */
#include "evaluator.h"

#include <math.h>
#include <stddef.h>

/*
 * A1.3 CORRECTED LAYER SELECTION / LOCAL ALTITUDE RESEARCH V3.
 *
 * The six hexadecimal thresholds below are the upward-rounded native
 * geometric altitudes derived from exact integer rational arithmetic:
 *
 *     z_b = (6'356'766 * H_b) / (6'356'766 - H_b)
 *
 * At equality, the input enters the new layer. The experiment intentionally
 * rejects untested FP ABIs at compile time rather than silently applying
 * x86 binary32/binary64/extended thresholds to an incompatible format.
 * The experiment is not a portable final BBTC implementation; a portable
 * threshold derivation or format-specific validated table is still required.
 *
 * Strategy: threshold_fma. The fixed pressure states are unchanged from the
 * source-verified V2 experiment and NOT arbitrary measurements.
 *
 * Input is the exact already-represented long double value. Ambient C rounding
 * mode is required to be FE_TONEAREST by the experimental driver.
 * No projectile, BBTC public API, network, allocation, or mutable state.
 */
#include <float.h>

static_assert(FLT_RADIX == 2 && LDBL_MANT_DIG == 64 && sizeof(long double) == 16,
              "Unsupported native floating-point ABI for A1.3 research thresholds");

/* All historical USSA76 constants are represented in this native family. */
#define EARTH_RADIUS_M                      6'356'766.0L
#define STANDARD_GRAVITY_M_PER_S2                   9.80665L
#define UNIVERSAL_GAS_CONSTANT_J_PER_KMOL_K     8'314.32L
#define REFERENCE_MOLAR_MASS_KG_PER_KMOL           28.9644L
#define REFERENCE_TEMPERATURE_K                   288.15L
#define REFERENCE_PRESSURE_PA                 101'325.0L
#define HEAT_CAPACITY_RATIO                         1.40L

/**
 * @brief Evaluate the experimental lower reference atmosphere.
 *
 * 1. Validate the pointer, NaN, infinity and closed geometric domain.
 * 2. Select the layer by exact-input geometric ceiling thresholds.
 * 3. Select source-derived immutable layer-base states and compute H-H_b
 *    with a native fused multiply-add (no rounded large H subtraction).
 * 4. Evaluate molecular-scale T_m and hydrostatic local pressure.
 * 5. Interpolate source Table 8's geometric-height M/M0 values.
 * 6. Set kinetic T = T_m*(M/M0), rho = p*M0/(R_star*T_m) and the
 *    *formal* acoustic coefficient sqrt(gamma*R_star*T_m/M0).
 *
 * The standard's tabular coefficients are treated as nominal inputs rather
 * than observations. Its tabular rounding is not an excuse for an inaccurate
 * implementation. The Table 8 interpolation is the BBTC A1 proposal.
 *
 * @param geometric_altitude_m Geometric altitude in metres, range [0, 86000].
 * @param out_sample Output destination, exact zero on every error if nonnull.
 * @return SUCCESS, INVALID_ARGUMENT, NAN_INPUT, NONFINITE_INPUT,
 *         OUTSIDE_DOMAIN, or NUMERICAL_FAILURE.
 * @warning Formal sound speed does not establish continuum applicability in
 *          the mesopause/thermosphere transition. This does not compute winds
 *          or humidity, and must not be used as a physical upper atmosphere.
 */
a13_status_e
a13_evaluate_long_double(long double geometric_altitude_m,
                         a13_sample_long_double_t* out_sample)
{
    if (out_sample == NULL)
        return A13_STATUS_INVALID_ARGUMENT;

    /* Transactional output: every reported failure preserves exact zero. */
    *out_sample = (a13_sample_long_double_t){0};

    if (isnan(geometric_altitude_m))
        return A13_STATUS_NAN_INPUT;

    if (!isfinite(geometric_altitude_m))
        return A13_STATUS_NONFINITE_INPUT;

    if (geometric_altitude_m < 0.0L || geometric_altitude_m > 86'000.0L)
        return A13_STATUS_OUTSIDE_DOMAIN;

    /* Table 4: geopotential heights (m) and molecular-temperature lapse (K/m). */
    const long double layer_base_h_m[7] =
    {
             0.0L,
        11'000.0L,
        20'000.0L,
        32'000.0L,
        47'000.0L,
        51'000.0L,
        71'000.0L
    };
    const long double lapse_k_per_m[7] =
    {
        -0.0065L,
         0.0L,
         0.001L,
         0.0028L,
         0.0L,
        -0.0028L,
        -0.002L
    };

    /* Table 8: geometric altitude (m) and rounded M/M0 samples, 80–86 km. */
    const long double molecular_height_m[13] =
    {
        80'000.0L,
        80'500.0L,
        81'000.0L,
        81'500.0L,
        82'000.0L,
        82'500.0L,
        83'000.0L,
        83'500.0L,
        84'000.0L,
        84'500.0L,
        85'000.0L,
        85'500.0L,
        86'000.0L
    };
    const long double molecular_mass_ratio[13] =
    {
        1.000000L,
        0.999996L,
        0.999989L,
        0.999971L,
        0.999941L,
        0.999909L,
        0.999870L,
        0.999829L,
        0.999786L,
        0.999741L,
        0.999694L,
        0.999641L,
        0.999579L
    };

    const long double gravity_mass_over_r =
        STANDARD_GRAVITY_M_PER_S2 * REFERENCE_MOLAR_MASS_KG_PER_KMOL /
        UNIVERSAL_GAS_CONSTANT_J_PER_KMOL_K;

    /*
     * V2 boundary-state experiment: these immutable reference values are
     * calculated from the source's exact *nominal decimal constants* and
     * hydrostatic equations using 70-digit Decimal arithmetic.
     *
     * - There are seven geopotential base heights (Table 4).
     * - Temperature and pressure entries correspond to those heights.
     * - Decimal literals carry more significant digits than any tested
     *   C floating family; the compiler rounds them to the native type.
     * - This table is a *derived reference model*, NOT a direct claim that
     *   USSA76 printed these full-precision pressure values.
     * - Future public implementation must preserve scientific provenance
     *   and validate another toolchain's literal conversion.
     *
     * Source generation method (to be independently revalidated before
     * acceptance): the A1 Decimal oracle's _layer_bases() function.
     */
    static const long double layer_base_temperature_k[7] =
    {
        2.881500000000000000000000000000000000000000E+2L,
        2.166500000000000000000000000000000000000000E+2L,
        2.166500000000000000000000000000000000000000E+2L,
        2.286500000000000000000000000000000000000000E+2L,
        2.706500000000000000000000000000000000000000E+2L,
        2.706500000000000000000000000000000000000000E+2L,
        2.146500000000000000000000000000000000000000E+2L
    };

    static const long double layer_base_pressure_pa[7] =
    {
        1.013250000000000000000000000000000000000000E+5L,
        2.263206397346293019863041119738469677499962E+4L,
        5.474888669677779558107667403674313378354644E+3L,
        8.680186847552273301151554675561262817490029E+2L,
        1.109063055549658773012936289252013647774977E+2L,
        6.693887311868726604098998251983869696769250E+1L,
        3.956420428040728653635583596404628601594690E+0L
    };

    /* Each threshold is an upward-rounded representation of the exact
     * inverse-geopotential boundary. An already represented input at or
     * above threshold belongs to the new layer. See the A1 rational audit. */
    static const long double layer_geometric_ceiling_m[6] =
    {
        0xa.c2c4575c0785a0ap+10L,
        0x9.cbe3f53353ce8cfp+11L,
        0xf.b43ce733e17e6e6p+11L,
        0xb.8f6179bde6f41e7p+12L,
        0xc.8d47ac8c17ad769p+12L,
        0x8.c3cfc3f1184c904p+13L,
    };

    size_t selected_layer = 0;
    for (size_t boundary = 0; boundary < 6; ++boundary)
        if (geometric_altitude_m >= layer_geometric_ceiling_m[boundary])
            selected_layer = boundary + 1;

    const long double base_temperature_k = layer_base_temperature_k[selected_layer];
    const long double base_pressure_pa = layer_base_pressure_pa[selected_layer];

    /*
     * Relative geopotential altitude is evaluated without cancellation of
     * two nearly equal ~11,000 m values. The exact identity is
     *
     *   H(z) - Hb = ((Re - Hb)*z - Re*Hb)/(Re + z).
     *
     * The fused multiply-add rounds the numerator only once. This is an
     * experimental numerical transformation, not a physics-model change.
     */
    const long double hb_m = layer_base_h_m[selected_layer];
    const long double dh_m = fmal(EARTH_RADIUS_M - hb_m,
                                   geometric_altitude_m,
                                   -(EARTH_RADIUS_M * hb_m)) /
        (EARTH_RADIUS_M + geometric_altitude_m);
    const long double gradient_k_per_m        = lapse_k_per_m[selected_layer];
    const long double molecular_temperature_k = base_temperature_k + gradient_k_per_m * dh_m;
    long double pressure_pa;

    if (gradient_k_per_m == 0.0L)
        pressure_pa = base_pressure_pa * expl(-gravity_mass_over_r * dh_m / base_temperature_k);

    else
    {
        /* Stable native-family evaluation of the non-isothermal law. */
        const long double scaled_change = gradient_k_per_m * dh_m / base_temperature_k;
        const long double exponent      = -gravity_mass_over_r / gradient_k_per_m;
        pressure_pa = base_pressure_pa * expl(exponent * log1pl(scaled_change));
    }

    /* Molecular mass is constant below 80 km and interpolated above it. */
    long double weight_ratio = 1.0L;
    if (geometric_altitude_m > 80'000.0L)
    {
        for (size_t knot = 1; knot < 13; ++knot)
        {
            if (geometric_altitude_m <= molecular_height_m[knot])
            {
                const long double low_z_m  = molecular_height_m[knot - 1];
                const long double high_z_m = molecular_height_m[knot];

                const long double fraction =
                    (geometric_altitude_m - low_z_m) / (high_z_m - low_z_m);

                weight_ratio = molecular_mass_ratio[knot - 1] + fraction *
                    (molecular_mass_ratio[knot] - molecular_mass_ratio[knot - 1]);
                break;
            }
        }
    }

    /*
     * IMPORTANT: Do NOT replace T_m in density/acoustic equations with
     * T_kinetic. The published lower-region closure is expressed using the
     * standard's *reference* molar mass and molecular-scale temperature.
     */
    const long double kinetic_temperature_k = molecular_temperature_k * weight_ratio;
    const long double density_kg_per_m3 = pressure_pa
                                        * REFERENCE_MOLAR_MASS_KG_PER_KMOL
                                        / (UNIVERSAL_GAS_CONSTANT_J_PER_KMOL_K * molecular_temperature_k);

    const long double formal_speed_of_sound_m_per_s = sqrtl(HEAT_CAPACITY_RATIO
                                                          * UNIVERSAL_GAS_CONSTANT_J_PER_KMOL_K
                                                          * molecular_temperature_k
                                                          / REFERENCE_MOLAR_MASS_KG_PER_KMOL
    );

    if (!isfinite(kinetic_temperature_k)
     || !isfinite(pressure_pa)
     || !isfinite(density_kg_per_m3)
     || !isfinite(formal_speed_of_sound_m_per_s)
     || kinetic_temperature_k         <= 0.0L
     || pressure_pa                   <= 0.0L
     || density_kg_per_m3             <= 0.0L
     || formal_speed_of_sound_m_per_s <= 0.0L)
    {
        return A13_STATUS_NUMERICAL_FAILURE;
    }

    const a13_sample_long_double_t result =
    {
        .temperature_k          = kinetic_temperature_k,
        .absolute_pressure_pa   = pressure_pa,
        .air_density_kg_per_m3  = density_kg_per_m3,
        .speed_of_sound_m_per_s = formal_speed_of_sound_m_per_s
    };

    *out_sample = result;
    return A13_STATUS_SUCCESS;
}
