/**
 * @file dimensionless_body_rates.c
 * @brief EB4.1 range-safe dimensionless projectile body-rate evaluation.
 *
 * The physical definition is compact:
 *
 *     rate_hat = angular_rate * reference_diameter / (2 * relative_air_speed)
 *
 * but a literal evaluation is not numerically robust over the full native
 * floating-point range. For example:
 *
 * - `angular_rate * diameter` can overflow although division by a large speed
 *   would bring the final result back into range;
 * - `2 * speed` can overflow although the final quotient is ordinary;
 * - `diameter / (2 * speed)` can underflow to zero although multiplication by
 *   a large angular rate would produce a representable nonzero final value.
 *
 * EB4.1 therefore separates significands from powers of two. `frexp*()` gives
 * a power-of-two decomposition of each positive finite magnitude:
 *
 *     x = m_x * 2^e_x, with 0.5 <= m_x < 1
 *
 * so the requested magnitude can be rearranged as:
 *
 *     |omega| * d / (2 * V)
 *
 *       = (m_omega * m_d / m_V)
 *         * 2^(e_omega + e_d - e_V - 1)
 *
 * The significand arithmetic stays in a small, safe interval. The exponent is
 * accumulated separately without signed overflow, then `ldexp*()` performs
 * native-family power-of-two reconstruction. This is an algebraic reformulation of the
 * sealed equation, not a different physical model.
 *
 * A zero angular-rate component is handled before decomposition. That matters:
 * zero must remain exact +0 even when `d / (2 * V)` would itself overflow or
 * underflow if materialized as a common scale.
 *
 * No aerodynamic damping or gyroscopic moment is computed here. EB1.1 already
 * owns rigid-body Euler coupling; EB4.1 only supplies nondimensional body-rate
 * coordinates for later aerodynamic models.
 */

#include <bbtc/external_ballistics/dimensionless_body_rates.h>

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>


/**
 * @brief Classification of the final power-of-two reconstruction exponent.
 *
 * EB4.1 ultimately calls `ldexp*()`, whose exponent argument has type `int`.
 * The mathematical exponent assembled from several `frexp*()` results may lie
 * above, within, or below that range.
 */
typedef enum bbtc_eb_reconstruction_exponent_class_e
{
    BBTC_EB_RECONSTRUCTION_EXPONENT_BELOW_INT = -1,
    BBTC_EB_RECONSTRUCTION_EXPONENT_WITHIN_INT = 0,
    BBTC_EB_RECONSTRUCTION_EXPONENT_ABOVE_INT = 1
}
bbtc_eb_reconstruction_exponent_class_e;


/**
 * @brief Return the unsigned magnitude of an `int` without negating INT_MIN.
 *
 * Writing `-value` directly is undefined when `value == INT_MIN`. Offsetting by
 * one before negation keeps the signed intermediate representable, after which
 * the final unit is restored in `uintmax_t`.
 */
static uintmax_t
bbtc_eb_int_magnitude(int value)
{
    if (value >= 0)
        return (uintmax_t)value;

    return (uintmax_t)(-(value + 1)) + UINTMAX_C(1);
}


/**
 * @brief Append one signed exponent term to positive/negative magnitude lists.
 *
 * `negate != 0` represents an algebraic minus sign in front of `value`. Keeping
 * sign and magnitude separate avoids requiring any signed integer type wider
 * than `int`.
 */
static void
bbtc_eb_append_exponent_term(
    int value,
    int negate,
    uintmax_t* positive_terms,
    size_t* positive_count,
    uintmax_t* negative_terms,
    size_t* negative_count
)
{
    const uintmax_t magnitude = bbtc_eb_int_magnitude(value);

    if (magnitude == UINTMAX_C(0))
        return;

    int is_negative = value < 0;

    if (negate != 0)
        is_negative = !is_negative;

    if (is_negative != 0)
    {
        negative_terms[*negative_count] = magnitude;
        ++*negative_count;
    }
    else
    {
        positive_terms[*positive_count] = magnitude;
        ++*positive_count;
    }
}


/**
 * @brief Combine EB4.1 reconstruction exponents without signed overflow.
 *
 * The required exponent is
 *
 *     e_rate + e_diameter - e_speed - 1 + e_normalization.
 *
 * A tempting implementation casts each `int` exponent to `intmax_t` and sums
 * them. That is safe on common POSIX/Windows targets where `intmax_t` is wider
 * than `int`, but ISO C does not require that relationship. If `intmax_t` and
 * `int` have the same range, several individually valid `frexp*()` exponents
 * can overflow the accumulator before opposite-signed terms cancel.
 *
 * This routine stays portable without arbitrary-precision arithmetic:
 *
 * 1. represent each term as an unsigned magnitude plus a sign;
 * 2. cancel opposite-signed magnitudes pairwise without ever adding them;
 * 3. after cancellation, only one sign can remain;
 * 4. accumulate the residual while comparing against the actual `int` bound.
 *
 * Therefore no signed intermediate can overflow, no same-signed unsigned sum is
 * formed beyond the target bound, and recoverable cancellation is preserved.
 */
static bbtc_eb_reconstruction_exponent_class_e
bbtc_eb_combine_reconstruction_exponent(
    int angular_rate_exponent,
    int diameter_exponent,
    int speed_exponent,
    int normalization_exponent,
    int* out_exponent
)
{
    uintmax_t positive_terms[5] = {0};
    uintmax_t negative_terms[5] = {0};
    size_t positive_count = 0;
    size_t negative_count = 0;

    bbtc_eb_append_exponent_term(
        angular_rate_exponent,
        0,
        positive_terms,
        &positive_count,
        negative_terms,
        &negative_count
    );
    bbtc_eb_append_exponent_term(
        diameter_exponent,
        0,
        positive_terms,
        &positive_count,
        negative_terms,
        &negative_count
    );
    bbtc_eb_append_exponent_term(
        speed_exponent,
        1,
        positive_terms,
        &positive_count,
        negative_terms,
        &negative_count
    );
    bbtc_eb_append_exponent_term(
        1,
        1,
        positive_terms,
        &positive_count,
        negative_terms,
        &negative_count
    );
    bbtc_eb_append_exponent_term(
        normalization_exponent,
        0,
        positive_terms,
        &positive_count,
        negative_terms,
        &negative_count
    );

    /*
     * Cancel first so a huge positive and huge negative contribution can still
     * recover a small representable exponent. No addition occurs in this phase.
     */
    for (size_t positive = 0; positive < positive_count; ++positive)
    {
        for (size_t negative = 0; negative < negative_count; ++negative)
        {
            const uintmax_t cancelled =
                positive_terms[positive] < negative_terms[negative]
                ? positive_terms[positive]
                : negative_terms[negative];

            positive_terms[positive] -= cancelled;
            negative_terms[negative] -= cancelled;
        }
    }

    uintmax_t positive_total = UINTMAX_C(0);
    const uintmax_t positive_limit = (uintmax_t)INT_MAX;

    for (size_t index = 0; index < positive_count; ++index)
    {
        if (positive_terms[index] > positive_limit - positive_total)
            return BBTC_EB_RECONSTRUCTION_EXPONENT_ABOVE_INT;

        positive_total += positive_terms[index];
    }

    if (positive_total != UINTMAX_C(0))
    {
        *out_exponent = (int)positive_total;
        return BBTC_EB_RECONSTRUCTION_EXPONENT_WITHIN_INT;
    }

    uintmax_t negative_total = UINTMAX_C(0);
    const uintmax_t negative_limit = bbtc_eb_int_magnitude(INT_MIN);

    for (size_t index = 0; index < negative_count; ++index)
    {
        if (negative_terms[index] > negative_limit - negative_total)
            return BBTC_EB_RECONSTRUCTION_EXPONENT_BELOW_INT;

        negative_total += negative_terms[index];
    }

    if (negative_total == negative_limit)
    {
        *out_exponent = INT_MIN;
        return BBTC_EB_RECONSTRUCTION_EXPONENT_WITHIN_INT;
    }

    *out_exponent = -(int)negative_total;

    return BBTC_EB_RECONSTRUCTION_EXPONENT_WITHIN_INT;
}

/**
 * @brief Define one completely native EB4.1 scalar family.
 *
 * The macro shares control-flow structure, but every expansion performs its
 * arithmetic in the supplied native scalar type and calls the matching
 * `fabs*`, `frexp*`, and `ldexp*` functions. No family routes values through
 * another precision family.
 */
#define BBTC_EB_DEFINE_DIMENSIONLESS_BODY_RATE_FAMILY(                         \
    SUFFIX,                                                                     \
    SCALAR,                                                                     \
    VEC_T,                                                                      \
    RESULT_T,                                                                   \
    FABS_FN,                                                                    \
    FREXP_FN,                                                                   \
    LDEXP_FN                                                                    \
)                                                                               \
    static bbtc_status_e                                                        \
    bbtc_eb_dimensionless_body_rate_component_##SUFFIX(                         \
        const SCALAR angular_rate_rad_per_s,                                    \
        const SCALAR reference_diameter_m,                                      \
        const SCALAR relative_air_speed_m_per_s,                                \
        SCALAR* const out_parameter                                             \
    )                                                                           \
    {                                                                           \
        /*                                                                      \
         * Exact zero is a meaningful component result and must not be exposed\
         * to a possibly extreme common scale. Comparing with zero also catches\
         * native negative zero; storage is explicitly canonical positive zero.\
         */                                                                     \
        if (angular_rate_rad_per_s == (SCALAR)0)                                \
        {                                                                       \
            *out_parameter = (SCALAR)0;                                         \
            return BBTC_STATUS_SUCCESS;                                         \
        }                                                                       \
                                                                                \
        const SCALAR angular_rate_magnitude =                                   \
            FABS_FN(angular_rate_rad_per_s);                                    \
                                                                                \
        int angular_rate_exponent = 0;                                          \
        int diameter_exponent = 0;                                              \
        int speed_exponent = 0;                                                 \
                                                                                \
        const SCALAR angular_rate_mantissa = FREXP_FN(                          \
            angular_rate_magnitude,                                             \
            &angular_rate_exponent                                              \
        );                                                                      \
        const SCALAR diameter_mantissa = FREXP_FN(                              \
            reference_diameter_m,                                               \
            &diameter_exponent                                                  \
        );                                                                      \
        const SCALAR speed_mantissa = FREXP_FN(                                 \
            relative_air_speed_m_per_s,                                         \
            &speed_exponent                                                     \
        );                                                                      \
                                                                                \
        /*                                                                      \
         * Every mantissa above lies in [0.5, 1). Therefore this intermediate\
         * lies in [0.25, 2), far from either finite-range boundary.           \
         */                                                                     \
        const SCALAR raw_mantissa =                                             \
            (angular_rate_mantissa * diameter_mantissa) / speed_mantissa;       \
                                                                                \
        int normalization_exponent = 0;                                         \
        const SCALAR normalized_mantissa = FREXP_FN(                            \
            raw_mantissa,                                                       \
            &normalization_exponent                                             \
        );                                                                      \
                                                                                \
        /*                                                                      \
         * The factor of two in omega*d/(2V) contributes the explicit -1        \
         * inside the portable exponent combiner. The helper preserves          \
         * cancellation without assuming an integer type wider than `int`.      \
         */                                                                     \
        int final_exponent = 0;                                                 \
        const bbtc_eb_reconstruction_exponent_class_e exponent_class =          \
            bbtc_eb_combine_reconstruction_exponent(                            \
                angular_rate_exponent,                                          \
                diameter_exponent,                                              \
                speed_exponent,                                                 \
                normalization_exponent,                                         \
                &final_exponent                                                 \
            );                                                                  \
                                                                                \
        if (exponent_class == BBTC_EB_RECONSTRUCTION_EXPONENT_ABOVE_INT)        \
            return BBTC_STATUS_NUMERICAL_FAILURE;                               \
                                                                                \
        if (exponent_class == BBTC_EB_RECONSTRUCTION_EXPONENT_BELOW_INT)        \
        {                                                                       \
            *out_parameter = (SCALAR)0;                                         \
            return BBTC_STATUS_SUCCESS;                                         \
        }                                                                       \
                                                                                \
        const SCALAR magnitude = LDEXP_FN(                                      \
            normalized_mantissa,                                                \
            final_exponent                                                      \
        );                                                                      \
                                                                                \
        if (!isfinite(magnitude))                                               \
            return BBTC_STATUS_NUMERICAL_FAILURE;                               \
                                                                                \
        /*                                                                      \
         * A nonzero mathematical result may legitimately round to zero at the\
         * selected family's lower range boundary. Do not attach the input    \
         * sign afterward: that would manufacture forbidden negative zero.     \
         */                                                                     \
        if (magnitude == (SCALAR)0)                                             \
        {                                                                       \
            *out_parameter = (SCALAR)0;                                         \
            return BBTC_STATUS_SUCCESS;                                         \
        }                                                                       \
                                                                                \
        *out_parameter = angular_rate_rad_per_s < (SCALAR)0                     \
            ? -magnitude                                                        \
            : magnitude;                                                        \
                                                                                \
        return BBTC_STATUS_SUCCESS;                                             \
    }                                                                           \
                                                                                \
                                                                                \
    bbtc_status_e                                                               \
    bbtc_eb_dimensionless_body_rates_evaluate_##SUFFIX(                         \
        const VEC_T* const angular_velocity_body_rad_per_s,                     \
        const SCALAR reference_diameter_m,                                      \
        const SCALAR projectile_relative_to_air_speed_m_per_s,                  \
        RESULT_T* const out_rates                                               \
    )                                                                           \
    {                                                                           \
        if (out_rates == NULL)                                                  \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        if (angular_velocity_body_rad_per_s == NULL)                            \
        {                                                                       \
            *out_rates = (RESULT_T){0};                                         \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
        }                                                                       \
                                                                                \
        /*                                                                      \
         * Snapshot input before fail-closed output initialization. Overlap is\
         * outside the contract, but this also avoids gratuitous self-clobber. \
         */                                                                     \
        const VEC_T angular_velocity = *angular_velocity_body_rad_per_s;         \
                                                                                \
        *out_rates = (RESULT_T){0};                                             \
                                                                                \
        const SCALAR caller_values[] =                                          \
        {                                                                       \
            angular_velocity.x,                                                 \
            angular_velocity.y,                                                 \
            angular_velocity.z,                                                 \
            reference_diameter_m,                                               \
            projectile_relative_to_air_speed_m_per_s                            \
        };                                                                      \
                                                                                \
        /*                                                                      \
         * Diagnostic precedence is global: any NaN outranks every infinity  \
         * anywhere else in the complete request.                               \
         */                                                                     \
        for (size_t index = 0; index < sizeof(caller_values) /                  \
                sizeof(caller_values[0]); ++index)                              \
        {                                                                       \
            if (isnan(caller_values[index]))                                    \
                return BBTC_STATUS_NAN_INPUT;                                   \
        }                                                                       \
                                                                                \
        for (size_t index = 0; index < sizeof(caller_values) /                  \
                sizeof(caller_values[0]); ++index)                              \
        {                                                                       \
            if (!isfinite(caller_values[index]))                                \
                return BBTC_STATUS_NONFINITE_INPUT;                             \
        }                                                                       \
                                                                                \
        if (!(reference_diameter_m > (SCALAR)0)                                \
            || !(projectile_relative_to_air_speed_m_per_s > (SCALAR)0))        \
        {                                                                       \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                  \
        }                                                                       \
                                                                                \
        RESULT_T result = {0};                                                  \
        bbtc_status_e status =                                                  \
            bbtc_eb_dimensionless_body_rate_component_##SUFFIX(                 \
                angular_velocity.x,                                             \
                reference_diameter_m,                                           \
                projectile_relative_to_air_speed_m_per_s,                       \
                &result.spin_rate_parameter                                     \
            );                                                                  \
                                                                                \
        if (status != BBTC_STATUS_SUCCESS)                                      \
            return status;                                                      \
                                                                                \
        status = bbtc_eb_dimensionless_body_rate_component_##SUFFIX(            \
            angular_velocity.y,                                                 \
            reference_diameter_m,                                               \
            projectile_relative_to_air_speed_m_per_s,                           \
            &result.pitch_rate_parameter                                        \
        );                                                                      \
                                                                                \
        if (status != BBTC_STATUS_SUCCESS)                                      \
            return status;                                                      \
                                                                                \
        status = bbtc_eb_dimensionless_body_rate_component_##SUFFIX(            \
            angular_velocity.z,                                                 \
            reference_diameter_m,                                               \
            projectile_relative_to_air_speed_m_per_s,                           \
            &result.yaw_rate_parameter                                          \
        );                                                                      \
                                                                                \
        if (status != BBTC_STATUS_SUCCESS)                                      \
            return status;                                                      \
                                                                                \
        *out_rates = result;                                                    \
        return BBTC_STATUS_SUCCESS;                                             \
    }


BBTC_EB_DEFINE_DIMENSIONLESS_BODY_RATE_FAMILY(float,
                                              float,
                                              bbtc_eb_vec3_float_t,
                                              bbtc_eb_dimensionless_body_rates_float_t,
                                              fabsf,
                                              frexpf,
                                              ldexpf
)

BBTC_EB_DEFINE_DIMENSIONLESS_BODY_RATE_FAMILY(double,
                                              double,
                                              bbtc_eb_vec3_double_t,
                                              bbtc_eb_dimensionless_body_rates_double_t,
                                              fabs,
                                              frexp,
                                              ldexp
)

BBTC_EB_DEFINE_DIMENSIONLESS_BODY_RATE_FAMILY(long_double,
                                              long double,
                                              bbtc_eb_vec3_long_double_t,
                                              bbtc_eb_dimensionless_body_rates_long_double_t,
                                              fabsl,
                                              frexpl,
                                              ldexpl
)

#undef BBTC_EB_DEFINE_DIMENSIONLESS_BODY_RATE_FAMILY
