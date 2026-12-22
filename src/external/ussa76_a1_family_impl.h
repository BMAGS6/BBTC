/**
 * @file
 * @brief Internal per-native-family implementation template for USSA76 A1.
 *
 * @details Included by three separate C23 translation units with their native
 * arithmetic, constants and math functions. Do not include directly.
 * The implementation preserves the accepted nominal D01-D09 model, with no
 * code or header dependency on the historical experimental V3 evaluator.
 */
#include <bbtc/external_ballistics/ussa76_a1.h>

#include "ussa76_a1_exact_internal.h"

#include <stddef.h>
#include <math.h>
#include <fenv.h>
#include <float.h>

#ifdef __FAST_MATH__
#   error "USSA76 A1 requires compilation without -ffast-math"
#endif

#define A1_JOIN_INNER(a, b) a##b
#define A1_JOIN(a, b) A1_JOIN_INNER(a, b)
#define A1_FUNC(prefix) A1_JOIN(prefix, A1_SUFFIX)

/**
 * @brief Recover the native value's exact binary significand/exponent.
 */
static int A1_FUNC(a1_compare_boundary_)(A1_TYPE value, uint32_t h)
{
    if (!isfinite(value) || value < A1_LIT(10'000.0))
        return -1;

    int exponent       = 0;
    A1_TYPE fraction   = A1_FREXP(value, &exponent);
    a1_big_uint_t bits = {0};

    for (int i = 0; i < A1_MANTISSA_BITS; ++i)
    {
        fraction *= A1_LIT(2.0);
        const uint32_t digit = fraction >= A1_LIT(1.0) ? 1u : 0u;

        if (digit != 0u)
            fraction -= A1_LIT(1.0);
        if (!a1_big_append_bit(&bits, digit))
            return -2;
    }

    if (fraction != A1_LIT(0.0))
        return -2;

    return a1_exact_boundary_relation(&bits, exponent - A1_MANTISSA_BITS, h);
}


/**
 * @brief Runtime-check an initial target ABI; never silently demote.
 */
static bool A1_FUNC(a1_supported_abi_)(void)
{
#if defined(__linux__) && defined(__x86_64__)
    return FLT_RADIX           == 2
        && FLT_MANT_DIG        == 24
        && DBL_MANT_DIG        == 53
        && LDBL_MANT_DIG       == 64
        && sizeof(float)       == 4
        && sizeof(double)      == 8
        && sizeof(long double) == 16
        && A1_MANTISSA_BITS    == A1_EXPECTED_BITS
        && sizeof(A1_TYPE)     == A1_EXPECTED_SIZE;
#else
    return false;
#endif
}

bbtc_status_e A1_FUNC(bbtc_eb_ussa76_a1_init_)(A1_CONTEXT* out_context)
{
    if (out_context == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_context = (A1_CONTEXT){0};

    if (!A1_FUNC(a1_supported_abi_)() || fegetround() != FE_TONEAREST)
        return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

    A1_CONTEXT candidate = {0};
    for (size_t boundary = 0; boundary < A1_CUTOFF_COUNT; ++boundary)
    {
        const uint32_t h = a1_boundary_h_m[boundary];

        A1_TYPE cutoff = (A1_LIT(6'356'766.0) * (A1_TYPE)h)
            / (A1_TYPE)(A1_EARTH_RADIUS - h);

        int cmp = A1_FUNC(a1_compare_boundary_)(cutoff, h);
        unsigned moves = 0u;

        if (cmp == -2)
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

        while (cmp < 0)
        {
            cutoff = A1_NEXTAFTER(cutoff, (A1_TYPE)INFINITY);

            if (++moves > A1_MAX_CUTOFF_ADJUSTMENTS)
                return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

            cmp = A1_FUNC(a1_compare_boundary_)(cutoff, h);

            if (cmp == -2)
                return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
        }

        A1_TYPE before = A1_NEXTAFTER(cutoff, -(A1_TYPE)INFINITY);
        cmp = A1_FUNC(a1_compare_boundary_)(before, h);

        if (cmp == -2)
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

        while (cmp >= 0)
        {
            cutoff = before;
            before = A1_NEXTAFTER(cutoff, -(A1_TYPE)INFINITY);

            if (++moves > A1_MAX_CUTOFF_ADJUSTMENTS)
                return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

            cmp = A1_FUNC(a1_compare_boundary_)(before, h);

            if (cmp == -2)
                return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
        }

        if (cmp != -1
            || A1_FUNC(a1_compare_boundary_)(cutoff, h) < 0
            || (boundary > 0u && !(cutoff > candidate.layer_cutoff_geometric_m[boundary - 1u])))
        {
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
        }

        candidate.layer_cutoff_geometric_m[boundary] = cutoff;
    }

    candidate.ready = A1_READY_MAGIC;
    *out_context = candidate;

    return BBTC_STATUS_SUCCESS;
}

bbtc_status_e A1_FUNC(bbtc_eb_ussa76_a1_evaluate_)(const A1_CONTEXT* context,
                                                   A1_TYPE geometric_altitude_m,
                                                   A1_SAMPLE* out_sample)
{
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_sample = (A1_SAMPLE){0};
    if (context == NULL || context->ready != A1_READY_MAGIC)
        return BBTC_STATUS_INVALID_ARGUMENT;

    if (isnan(geometric_altitude_m))
        return BBTC_STATUS_NAN_INPUT;
    if (!isfinite(geometric_altitude_m))
        return BBTC_STATUS_NONFINITE_INPUT;
    if (geometric_altitude_m < A1_LIT(0.0)
        || geometric_altitude_m > A1_LIT(86'000.0))
    {
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    }

    if (!A1_FUNC(a1_supported_abi_)() || fegetround() != FE_TONEAREST)
        return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

    /* USSA76 Table 4 molecular-scale geopotential layer bases and lapse. */
    static const A1_TYPE base_height_m[7] =
    {
        A1_LIT(0.0), A1_LIT(11'000.0), A1_LIT(20'000.0),
        A1_LIT(32'000.0), A1_LIT(47'000.0), A1_LIT(51'000.0),
        A1_LIT(71'000.0)
    };

    static const A1_TYPE lapse_k_per_m[7] =
    {
        A1_LIT(-0.0065), A1_LIT(0.0), A1_LIT(0.001),
        A1_LIT(0.0028),  A1_LIT(0.0), A1_LIT(-0.0028),
        A1_LIT(-0.002)
    };

    static const A1_TYPE base_temperature_k[7] =
    {
        A1_LIT(2.881500000000000000000000000000000000000000E+2),
        A1_LIT(2.166500000000000000000000000000000000000000E+2),
        A1_LIT(2.166500000000000000000000000000000000000000E+2),
        A1_LIT(2.286500000000000000000000000000000000000000E+2),
        A1_LIT(2.706500000000000000000000000000000000000000E+2),
        A1_LIT(2.706500000000000000000000000000000000000000E+2),
        A1_LIT(2.146500000000000000000000000000000000000000E+2)
    };

    /*
     * These layer-base pressures are derived from exact nominal source
     * decimals, not individually measured or tabulated observations.
     */
    static const A1_TYPE base_pressure_pa[7] =
    {
        A1_LIT(1.013250000000000000000000000000000000000000E+5),
        A1_LIT(2.263206397346293019863041119738469677499962E+4),
        A1_LIT(5.474888669677779558107667403674313378354644E+3),
        A1_LIT(8.680186847552273301151554675561262817490029E+2),
        A1_LIT(1.109063055549658773012936289252013647774977E+2),
        A1_LIT(6.693887311868726604098998251983869696769250E+1),
        A1_LIT(3.956420428040728653635583596404628601594690E+0)
    };

    /*
     * Table 8 six-decimal geometric-altitude mass ratios; linear interpolation
     * is the explicitly approved BBTC convention D03, not a source mandate.
     */
    static const A1_TYPE mass_ratio[13] =
    {
        A1_LIT(1.000000), A1_LIT(0.999996), A1_LIT(0.999989),
        A1_LIT(0.999971), A1_LIT(0.999941), A1_LIT(0.999909),
        A1_LIT(0.999870), A1_LIT(0.999829), A1_LIT(0.999786),
        A1_LIT(0.999741), A1_LIT(0.999694), A1_LIT(0.999641),
        A1_LIT(0.999579)
    };

    size_t layer = 0u;

    for (size_t i = 0u; i < A1_CUTOFF_COUNT; ++i)
        if (geometric_altitude_m >= context->layer_cutoff_geometric_m[i])
            layer = i + 1u;

    const A1_TYPE earth_radius = A1_LIT(6'356'766.0);

    const A1_TYPE gravity_mass_over_r = A1_LIT(9.80665)
                                      * A1_LIT(28.9644)
                                      / A1_LIT(8314.32);

    const A1_TYPE hb = base_height_m[layer];

    const A1_TYPE delta_h = A1_FMA(earth_radius - hb,
                                   geometric_altitude_m,
                                   -(earth_radius * hb))
                            / (earth_radius + geometric_altitude_m);

    const A1_TYPE lapse       = lapse_k_per_m[layer];
    const A1_TYPE molecular_t = base_temperature_k[layer] + lapse * delta_h;

    A1_TYPE pressure;
    if (lapse == A1_LIT(0.0))
    {
        pressure = base_pressure_pa[layer]
                 * A1_EXP(-gravity_mass_over_r * delta_h / base_temperature_k[layer]);
    }

    else
    {
        const A1_TYPE scaled_change = lapse * delta_h / base_temperature_k[layer];
        const A1_TYPE exponent      = -gravity_mass_over_r / lapse;

        pressure = base_pressure_pa[layer] * A1_EXP(exponent * A1_LOG1P(scaled_change));
    }

    A1_TYPE ratio = A1_LIT(1.0);

    if (geometric_altitude_m > A1_LIT(80'000.0))
    {
        for (size_t i = 1u; i < 13u; ++i)
        {
            const A1_TYPE upper = A1_LIT(80'000.0) + (A1_TYPE)i * A1_LIT(500.0);
            if (geometric_altitude_m <= upper)
            {
                const A1_TYPE lower = upper - A1_LIT(500.0);
                const A1_TYPE fraction =
                    (geometric_altitude_m - lower) / (upper - lower);
                ratio = mass_ratio[i - 1u] + fraction * (mass_ratio[i] - mass_ratio[i - 1u]);
                break;
            }
        }
    }

    const A1_TYPE kinetic_t = molecular_t * ratio;
    const A1_TYPE density = pressure
                          * A1_LIT(28.9644)
                          / (A1_LIT(8314.32) * molecular_t);

    const A1_TYPE formal_sound = A1_SQRT(A1_LIT(1.40)
                                       * A1_LIT(8314.32)
                                       * molecular_t
                                       / A1_LIT(28.9644));

    if (!isfinite(kinetic_t)
        || !isfinite(pressure)
        || !isfinite(density)
        || !isfinite(formal_sound)
        || kinetic_t    <= A1_LIT(0.0)
        || pressure     <= A1_LIT(0.0)
        || density      <= A1_LIT(0.0)
        || formal_sound <= A1_LIT(0.0))
    {
        return BBTC_STATUS_NUMERICAL_FAILURE;
    }

    *out_sample = (A1_SAMPLE)
    {
        .temperature_k          = kinetic_t,
        .absolute_pressure_pa   = pressure,
        .air_density_kg_per_m3  = density,
        .speed_of_sound_m_per_s = formal_sound
    };
    return BBTC_STATUS_SUCCESS;
}

#undef A1_FUNC
#undef A1_JOIN
#undef A1_JOIN_INNER
