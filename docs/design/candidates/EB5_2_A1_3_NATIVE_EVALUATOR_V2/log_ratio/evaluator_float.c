/**
 * @file
 * @brief Experimental USSA76 lower-atmosphere evaluation in native float.
 *
 * @details
 * Scientific reference: U.S. Standard Atmosphere, 1976 (NASA-TM-X-74335;
 * NOAA-S/T-76-1562), Eqs. 18, 33a/b, 42 and 50; Tables 2, 4 and 8.
 * The pressure law accumulates native-family hydrostatic logarithmic pressure
 * ratios across source-defined layers, then exponentiates only once.
 * Unlike V1's per-layer pressure multiplication, this preserves pressure
 * products in logarithmic space; both paths begin from the same declared
 * sea-level state and are independent of query history.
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

/* All historical USSA76 constants are represented in this native family. */
#define EARTH_RADIUS_M                      6'356'766.0f
#define STANDARD_GRAVITY_M_PER_S2                   9.80665f
#define UNIVERSAL_GAS_CONSTANT_J_PER_KMOL_K     8'314.32f
#define REFERENCE_MOLAR_MASS_KG_PER_KMOL           28.9644f
#define REFERENCE_TEMPERATURE_K                   288.15f
#define REFERENCE_PRESSURE_PA                 101'325.0f
#define HEAT_CAPACITY_RATIO                         1.40f

/**
 * @brief Evaluate the experimental lower reference atmosphere.
 *
 * 1. Validate the pointer, NaN, infinity and closed geometric domain.
 * 2. Convert geometric z to geopotential H = R_e*z/(R_e+z).
 * 3. Accumulate source-defined hydrostatic log-pressure ratios.
 * 4. Evaluate molecular-scale T_m and apply one final exponential.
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
a13_evaluate_float(
    float geometric_altitude_m,
    a13_sample_float_t* out_sample
)
{
    if (out_sample == NULL)
    {
        return A13_STATUS_INVALID_ARGUMENT;
    }

    /* Transactional output: every reported failure preserves exact zero. */
    *out_sample = (a13_sample_float_t){0};

    if (isnan(geometric_altitude_m))
        return A13_STATUS_NAN_INPUT;

    if (!isfinite(geometric_altitude_m))
        return A13_STATUS_NONFINITE_INPUT;

    if (geometric_altitude_m < 0.0f || geometric_altitude_m > 86000.0f)
        return A13_STATUS_OUTSIDE_DOMAIN;

    /* Table 4: geopotential heights (m) and molecular-temperature lapse (K/m). */
    const float layer_base_h_m[7] =
    {
             0.0f,
        11'000.0f,
        20'000.0f,
        32'000.0f,
        47'000.0f,
        51'000.0f,
        71'000.0f
    };
    const float lapse_k_per_m[7] =
    {
        -0.0065f,
         0.0f,
         0.001f,
         0.0028f,
         0.0f,
        -0.0028f,
        -0.002f
    };

    /* Table 8: geometric altitude (m) and rounded M/M0 samples, 80–86 km. */
    const float molecular_height_m[13] =
    {
        80'000.0f,
        80'500.0f,
        81'000.0f,
        81'500.0f,
        82'000.0f,
        82'500.0f,
        83'000.0f,
        83'500.0f,
        84'000.0f,
        84'500.0f,
        85'000.0f,
        85'500.0f,
        86'000.0f
    };
    const float molecular_mass_ratio[13] =
    {
        1.000000f,
        0.999996f,
        0.999989f,
        0.999971f,
        0.999941f,
        0.999909f,
        0.999870f,
        0.999829f,
        0.999786f,
        0.999741f,
        0.999694f,
        0.999641f,
        0.999579f
    };

    const float geopotential_altitude_m =
        EARTH_RADIUS_M * geometric_altitude_m /
        (EARTH_RADIUS_M + geometric_altitude_m);
    const float gravity_mass_over_r =
        STANDARD_GRAVITY_M_PER_S2 * REFERENCE_MOLAR_MASS_KG_PER_KMOL /
        UNIVERSAL_GAS_CONSTANT_J_PER_KMOL_K;

    /*
     * Each completed layer contributes a dimensionless logarithmic pressure
     * ratio. Summing these terms is algebraically equivalent to multiplying
     * the corresponding pressure ratios, but has different rounding paths.
     * The sum is rebuilt from sea level for every call: no mutable state.
     */
    /*
     * Log-space pressure experiment (V2):
     *
     *   ln[p(H) / p0] = sum_i ln[p(H_i+1) / p(H_i)]
     *                   + ln[p(H) / p(H_selected)].
     *
     * The analytical logarithmic contributions use exactly the same USSA76
     * hydrostatic equations as V1, but we avoid repeated native exp calls
     * and their intermediate rounding at each completed layer. We multiply
     * by the (native, exactly representable) p0 only after the final exp.
     *
     * This is an *experiment*: accuracy must be measured against the
     * independently computed native-input Decimal oracle; it is not assumed
     * to improve every family or atmospheric output.
     */
    float base_temperature_k = REFERENCE_TEMPERATURE_K;
    float log_pressure_ratio = 0.0f;
    size_t selected_layer = 0;

    for (size_t layer = 0; layer < 7; ++layer)
        if (geopotential_altitude_m >= layer_base_h_m[layer])
            selected_layer = layer;

    for (size_t layer = 0; layer < selected_layer; ++layer)
    {
        const float dh_m              = layer_base_h_m[layer + 1] - layer_base_h_m[layer];
        const float gradient_k_per_m  = lapse_k_per_m[layer];
        const float top_temperature_k = base_temperature_k + gradient_k_per_m * dh_m;

        if (gradient_k_per_m == 0.0f)
            /* Isothermal hydrostatic continuation: p1=p0*exp(-g*M*dh/(R*T0)). */
            log_pressure_ratio += -gravity_mass_over_r * dh_m / base_temperature_k;

        else
        {
            /* Gradient layer: p1=p0*(T0/T1)^(g*M/(R*L)). */
            /*
             * Evaluate ln(T1/T0) via log1p(L*dh/T0), which avoids the
             * unnecessary near-unity subtraction in pow(T0/T1, exponent).
             * The source-equivalent expression is:
             *     p1 = p0 * exp[-g*M/(R*L) * ln(1 + L*dh/T0)].
             */
            const float scaled_change = gradient_k_per_m * dh_m / base_temperature_k;
            const float exponent      = -gravity_mass_over_r / gradient_k_per_m;
            log_pressure_ratio += exponent * log1pf(scaled_change);
        }
        base_temperature_k = top_temperature_k;
    }

    const float dh_m                    = geopotential_altitude_m - layer_base_h_m[selected_layer];
    const float gradient_k_per_m        = lapse_k_per_m[selected_layer];
    const float molecular_temperature_k = base_temperature_k + gradient_k_per_m * dh_m;
    /*
     * Append the partial layer's logarithmic pressure ratio. The base
     * pressure is not rounded at the boundary, because we have not yet
     * converted the accumulated logarithm back to pressure units.
     */
    if (gradient_k_per_m == 0.0f)
        log_pressure_ratio += -gravity_mass_over_r * dh_m / base_temperature_k;

    else
    {
        const float scaled_change = gradient_k_per_m * dh_m / base_temperature_k;
        const float exponent      = -gravity_mass_over_r / gradient_k_per_m;
        log_pressure_ratio += exponent * log1pf(scaled_change);
    }

    /* One exponential per successful evaluation instead of per layer. */
    const float pressure_pa = REFERENCE_PRESSURE_PA * expf(log_pressure_ratio);

    /* Molecular mass is constant below 80 km and interpolated above it. */
    float weight_ratio = 1.0f;

    if (geometric_altitude_m > 80000.0f)
    {
        for (size_t knot = 1; knot < 13; ++knot)
        {
            if (geometric_altitude_m <= molecular_height_m[knot])
            {
                const float low_z_m  = molecular_height_m[knot - 1];
                const float high_z_m = molecular_height_m[knot];

                const float fraction =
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
    const float kinetic_temperature_k = molecular_temperature_k * weight_ratio;
    const float density_kg_per_m3 = pressure_pa
                                  * REFERENCE_MOLAR_MASS_KG_PER_KMOL
                                  / (UNIVERSAL_GAS_CONSTANT_J_PER_KMOL_K * molecular_temperature_k);

    const float formal_speed_of_sound_m_per_s = sqrtf(HEAT_CAPACITY_RATIO
                                                    * UNIVERSAL_GAS_CONSTANT_J_PER_KMOL_K
                                                    * molecular_temperature_k
                                                    / REFERENCE_MOLAR_MASS_KG_PER_KMOL
    );

    if (!isfinite(kinetic_temperature_k)
     || !isfinite(pressure_pa)
     || !isfinite(density_kg_per_m3)
     || !isfinite(formal_speed_of_sound_m_per_s)
     || kinetic_temperature_k         <= 0.0f
     || pressure_pa                   <= 0.0f
     || density_kg_per_m3             <= 0.0f
     || formal_speed_of_sound_m_per_s <= 0.0f)
    {
        return A13_STATUS_NUMERICAL_FAILURE;
    }

    const a13_sample_float_t result =
    {
        .temperature_k          = kinetic_temperature_k,
        .absolute_pressure_pa   = pressure_pa,
        .air_density_kg_per_m3  = density_kg_per_m3,
        .speed_of_sound_m_per_s = formal_speed_of_sound_m_per_s
    };

    *out_sample = result;
    return A13_STATUS_SUCCESS;
}
