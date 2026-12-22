/**
 * @file
 * @brief Per-native-precision USSA76 upper kinetic-temperature kernel.
 *
 * @details This internal C23 implementation template is included exactly
 * once by each native floating family translation unit. Its caller defines
 * A2_TYPE, A2_SUFFIX, A2_LIT, A2_SQRT, A2_EXP, and A2_MANTISSA_BITS and A2_EXPECTED_BITS/SIZE.
 * It must not be compiled or included independently.
 *
 * Units are deliberately SI throughout: Z in metres and T in kelvins.
 * USSA76 gives most upper-altitude coefficients in kilometres; the decimal
 * coefficients below are the exact corresponding SI decimal representations.
 * No world-position transform, temperature interpolation, or extrapolation
 * is performed here.
 */
#include "ussa76_a2_temperature_internal.h"

#include <stddef.h>
#include <fenv.h>
#include <float.h>
#include <math.h>

#if __STDC_VERSION__ < 202311L
#   include <stdbool.h>
#endif

#ifdef __FAST_MATH__
#   error "USSA76 A2 temperature requires compilation without -ffast-math"
#endif

#define A2_JOIN_INNER(a, b) a##b
#define A2_JOIN(a, b) A2_JOIN_INNER(a, b)
#define A2_FUNCTION A2_JOIN(bbtc_eb_ussa76_a2_temperature_, A2_SUFFIX)

/**
 * @brief Reject unknown floating formats rather than silently downcasting.
 *
 * All precision families are required to match the initially supported ABI
 * because the same source profiles, native libm implementations, and strict
 * compiler options were used for the initial A1 qualification. This check
 * does not imply a general numerical accuracy certificate for A2.
 */
static bool A2_JOIN(a2_supported_abi_, A2_SUFFIX)(void)
{
#if defined(__linux__) && defined(__x86_64__)
    return FLT_RADIX           == 2
        && FLT_MANT_DIG        == 24
        && DBL_MANT_DIG        == 53
        && LDBL_MANT_DIG       == 64
        && sizeof(float)       == 4
        && sizeof(double)      == 8
        && sizeof(long double) == 16
        && A2_MANTISSA_BITS    == A2_EXPECTED_BITS
        && sizeof(A2_TYPE)     == A2_EXPECTED_SIZE;
#else
    return false;
#endif
}

bbtc_status_e A2_FUNCTION(A2_TYPE geometric_altitude_m, A2_TYPE* out_temperature_k)
{
    /* Transactional failure behavior: the caller never sees stale data. */
    if (out_temperature_k == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_temperature_k = A2_LIT(0.0);

    /* Preserve the public BBTC input-classification precedence used by A1. */
    if (isnan(geometric_altitude_m))
        return BBTC_STATUS_NAN_INPUT;

    if (!isfinite(geometric_altitude_m))
        return BBTC_STATUS_NONFINITE_INPUT;

    if (geometric_altitude_m < A2_LIT(86'000.0)
     || geometric_altitude_m > A2_LIT(1'000'000.0))
    {
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    }

    /* Nearby user-selectable rounding modes are not silently accepted. */
    if (!A2_JOIN(a2_supported_abi_, A2_SUFFIX)()
     || fegetround() != FE_TONEAREST)
    {
        return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
    }

    A2_TYPE temperature_k;

    if (geometric_altitude_m < A2_LIT(91'000.0))
    {
        /*
         * USSA76 equation (25), 86 <= Z < 91 km:
         *
         *     T(Z) = T_7 = 186.8673 K.
         *
         * This is KINETIC temperature. It is not the uncorrected molecular
         * temperature used by the lower-atmosphere hydrostatic equations.
         */
        temperature_k = A2_LIT(186.8673);
    }
    else if (geometric_altitude_m < A2_LIT(110'000.0))
    {
        /*
         * USSA76 equation (27), 91 <= Z < 110 km:
         *
         *     T(Z) = 263.1905 - 76.3232 * sqrt(1 - u^2) [K]
         *     u    = (Z - 91'000 m) / 19'942.9 m.
         *
         * The source parameter a is negative (-19.9429 km); it occurs
         * only squared, so the positive denominator is algebraically
         * equivalent. In this interval 0 <= u < 0.953; the radical is
         * strictly positive. No unrequested clamp of the radical occurs.
         *
         * NOTE: published coefficients are decimal-rounded. Their limiting
         * T(110 km from below) is approximately 239.999727 K, while the
         * adjacent region explicitly defines T_9 = 240.0 K. Do not alter
         * the source constants to hide the ~0.000273 K published mismatch.
         */
        const A2_TYPE u = (geometric_altitude_m - A2_LIT(91'000.0))
                        / A2_LIT(19'942.9);

        const A2_TYPE radicand = A2_LIT(1.0) - u * u;

        if (!(radicand > A2_LIT(0.0)))
            return BBTC_STATUS_NUMERICAL_FAILURE;

        temperature_k = A2_LIT(263.1905) - A2_LIT(76.3232) * A2_SQRT(radicand);
    }
    else if (geometric_altitude_m < A2_LIT(120'000.0))
    {
        /*
         * USSA76 equation (29), 110 <= Z < 120 km:
         *
         *     T(Z) = 240.0 K + (0.012 K/m) * (Z - 110'000 m).
         *
         * The 12 K/km gradient produces exactly 360 K at 120 km in
         * real arithmetic. Expressing Z-Z_9 in metres avoids converting
         * each altitude to rounded floating-point kilometres.
         */
        temperature_k = A2_LIT(240.0)
                      + A2_LIT(0.012)
                      * (geometric_altitude_m - A2_LIT(110'000.0));
    }
    else
    {
        /*
         * USSA76 equation (31), 120 <= Z <= 1000 km:
         *
         *     T(Z)   = 1000 K - 640 K * exp(-lambda * xi(Z))
         *     xi(Z)  = (Z - Z_10) * (r_0 + Z_10) / (r_0 + Z)
         *     r_0    = 6'356'766 m, Z_10 = 120'000 m,
         *     lambda = 0.01875 km^-1 = 0.00001875 m^-1.
         *
         * xi is a *modified altitude*, NOT geopotential altitude.
         * Using native exp avoids incorrectly treating 1000 K as a hard
         * temperature plateau; the curve approaches 1000 K asymptotically.
         * This is a reference solar-condition model, not real space weather.
         */
        const A2_TYPE radius_m = A2_LIT(6'356'766.0);
        const A2_TYPE base_m   = A2_LIT(120'000.0);
        const A2_TYPE xi_m     = ((geometric_altitude_m - base_m) * (radius_m + base_m))
                               / (radius_m + geometric_altitude_m);

        temperature_k = A2_LIT(1000.0)
                      - A2_LIT(640.0)
                      * A2_EXP(-A2_LIT(0.00001875) * xi_m);
    }

    if (!isfinite(temperature_k) || !(temperature_k > A2_LIT(0.0)))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    *out_temperature_k = temperature_k;
    return BBTC_STATUS_SUCCESS;
}

#undef A2_FUNCTION
#undef A2_JOIN
#undef A2_JOIN_INNER
