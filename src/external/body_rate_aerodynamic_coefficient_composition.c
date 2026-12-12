/**
 * @file body_rate_aerodynamic_coefficient_composition.c
 * @brief EB4.4 ordered binary composition of EB4.2 coefficient providers.
 *
 * EB4.4 introduces no new aerodynamic physics. It is an algebraic and dispatch
 * composition boundary around already reviewed providers.
 *
 * For successful nested results A and B, every body-axis coefficient is added
 * component-by-component. Nested provider order is observable and frozen:
 * first provider, then second provider. Applicability is the exact bitwise OR
 * of both successful nested results.
 *
 * Numeric request validation is intentionally delegated to the sealed EB4.2
 * dispatcher. This source owns composition-structure validation, sequencing,
 * native-family addition, generated-sum validation, and final transactionality.
 */
#include <math.h>
#include <stddef.h>

#include <bbtc/external_ballistics/body_rate_aerodynamic_coefficient_composition.h>


/**
 * @brief Define one native scalar family of the EB4.4 composition primitive.
 *
 * The control flow is genuinely type-independent, while every arithmetic
 * operation remains native to the supplied `SCALAR` family.
 *
 * The private provider callback delegates to the public direct evaluator so the
 * composition law, ordering, failure behavior, and applicability semantics live
 * in exactly one implementation.
 */
#define BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_COMPOSITION(                     \
    SUFFIX, SCALAR, ANGLES_T, RATES_T, RESULT_T, PROVIDER_T, COMPOSITION_T, DISPATCH_FN   \
)                                                                                         \
    bbtc_status_e                                                                         \
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_##SUFFIX(              \
        const COMPOSITION_T* const composition                                            \
    )                                                                                     \
    {                                                                                     \
        if (composition == NULL)                                                          \
            return BBTC_STATUS_INVALID_ARGUMENT;                                          \
                                                                                          \
        if (composition->first_provider.evaluate == NULL)                                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                                          \
                                                                                          \
        if (composition->second_provider.evaluate == NULL)                                \
            return BBTC_STATUS_INVALID_ARGUMENT;                                          \
                                                                                          \
        return BBTC_STATUS_SUCCESS;                                                       \
    }                                                                                     \
                                                                                          \
                                                                                          \
    bbtc_status_e                                                                         \
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_##SUFFIX(              \
        const COMPOSITION_T* const composition,                                           \
        const SCALAR mach_number,                                                         \
        const ANGLES_T* const aerodynamic_angles,                                         \
        const RATES_T* const dimensionless_body_rates,                                    \
        RESULT_T* const out_result                                                        \
    )                                                                                     \
    {                                                                                     \
        if (out_result == NULL)                                                           \
            return BBTC_STATUS_INVALID_ARGUMENT;                                          \
                                                                                          \
        if (composition == NULL                                                           \
            || aerodynamic_angles == NULL                                                 \
            || dimensionless_body_rates == NULL)                                          \
        {                                                                                 \
            *out_result = (RESULT_T){0};                                                  \
            return BBTC_STATUS_INVALID_ARGUMENT;                                          \
        }                                                                                 \
                                                                                          \
        /*                                                                                \
         * Copy every caller-owned record before clearing output. The contract            \
         * still leaves overlapping storage unsupported; these copies preserve            \
         * ordinary input immutability and transaction ordering.                          \
         */                                                                               \
        const COMPOSITION_T local_composition = *composition;                             \
        const ANGLES_T local_angles           = *aerodynamic_angles;                      \
        const RATES_T local_rates             = *dimensionless_body_rates;                \
                                                                                          \
        *out_result = (RESULT_T){0};                                                      \
                                                                                          \
        /*                                                                                \
         * Direct composition structural validity precedes nested request                 \
         * validation. The nested EB4.2 dispatcher remains the sole authority             \
         * for Mach, aerodynamic-angle, and body-rate validity.                           \
         */                                                                               \
        bbtc_status_e status =                                                            \
            bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_##SUFFIX(      \
                &local_composition                                                        \
            );                                                                            \
                                                                                          \
        if (status != BBTC_STATUS_SUCCESS)                                                \
            return status;                                                                \
                                                                                          \
        RESULT_T first_result  = {0};                                                     \
        RESULT_T second_result = {0};                                                     \
                                                                                          \
        /*                                                                                \
         * Provider order is public. A failing first provider short-circuits              \
         * the expression; the second provider is neither retried nor touched.            \
         */                                                                               \
        status = DISPATCH_FN(                                                             \
            &local_composition.first_provider,                                            \
            mach_number,                                                                  \
            &local_angles,                                                                \
            &local_rates,                                                                 \
            &first_result                                                                 \
        );                                                                                \
                                                                                          \
        if (status != BBTC_STATUS_SUCCESS)                                                \
            return status;                                                                \
                                                                                          \
        status = DISPATCH_FN(                                                             \
            &local_composition.second_provider,                                           \
            mach_number,                                                                  \
            &local_angles,                                                                \
            &local_rates,                                                                 \
            &second_result                                                                \
        );                                                                                \
                                                                                          \
        if (status != BBTC_STATUS_SUCCESS)                                                \
            return status;                                                                \
                                                                                          \
        SCALAR force_x =                                                                  \
            first_result.coefficients.force_x_coefficient                                 \
            + second_result.coefficients.force_x_coefficient;                             \
        SCALAR force_y =                                                                  \
            first_result.coefficients.force_y_coefficient                                 \
            + second_result.coefficients.force_y_coefficient;                             \
        SCALAR force_z =                                                                  \
            first_result.coefficients.force_z_coefficient                                 \
            + second_result.coefficients.force_z_coefficient;                             \
        SCALAR roll_moment =                                                              \
            first_result.coefficients.roll_moment_coefficient                             \
            + second_result.coefficients.roll_moment_coefficient;                         \
        SCALAR pitch_moment =                                                             \
            first_result.coefficients.pitch_moment_coefficient                            \
            + second_result.coefficients.pitch_moment_coefficient;                        \
        SCALAR yaw_moment =                                                               \
            first_result.coefficients.yaw_moment_coefficient                              \
            + second_result.coefficients.yaw_moment_coefficient;                          \
                                                                                          \
        /*                                                                                \
         * Nested success guarantees finite operands. Any nonfinite sum is                \
         * therefore generated by composition and is a numerical failure.                 \
         */                                                                               \
        if (!isfinite(force_x)                                                            \
            || !isfinite(force_y)                                                         \
            || !isfinite(force_z)                                                         \
            || !isfinite(roll_moment)                                                     \
            || !isfinite(pitch_moment)                                                    \
            || !isfinite(yaw_moment))                                                     \
        {                                                                                 \
            return BBTC_STATUS_NUMERICAL_FAILURE;                                         \
        }                                                                                 \
                                                                                          \
        /*                                                                                \
         * Canonicalize every exact algebraic zero to public positive zero.               \
         * This also covers unavoidable final underflow to exact zero.                    \
         */                                                                               \
        if (force_x == (SCALAR)0)                                                         \
            force_x = (SCALAR)0;                                                          \
        if (force_y == (SCALAR)0)                                                         \
            force_y = (SCALAR)0;                                                          \
        if (force_z == (SCALAR)0)                                                         \
            force_z = (SCALAR)0;                                                          \
        if (roll_moment == (SCALAR)0)                                                     \
            roll_moment = (SCALAR)0;                                                      \
        if (pitch_moment == (SCALAR)0)                                                    \
            pitch_moment = (SCALAR)0;                                                     \
        if (yaw_moment == (SCALAR)0)                                                      \
            yaw_moment = (SCALAR)0;                                                       \
                                                                                          \
        /*                                                                                \
         * Each nested dispatcher validated its mask. Bitwise OR therefore                \
         * preserves the exact union without fabricating a new limitation.                \
         */                                                                               \
        const bbtc_applicability_flags_t applicability_flags =                            \
            first_result.applicability_flags | second_result.applicability_flags;         \
                                                                                          \
        const RESULT_T result =                                                           \
        {                                                                                 \
            .coefficients =                                                               \
            {                                                                             \
                .force_x_coefficient      = force_x,                                      \
                .force_y_coefficient      = force_y,                                      \
                .force_z_coefficient      = force_z,                                      \
                .roll_moment_coefficient  = roll_moment,                                  \
                .pitch_moment_coefficient = pitch_moment,                                 \
                .yaw_moment_coefficient   = yaw_moment                                    \
            },                                                                            \
            .applicability_flags = applicability_flags                                    \
        };                                                                                \
                                                                                          \
        *out_result = result;                                                             \
        return BBTC_STATUS_SUCCESS;                                                       \
    }                                                                                     \
                                                                                          \
                                                                                          \
    static bbtc_status_e                                                                  \
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_callback_##SUFFIX(              \
        const void* const context,                                                        \
        const SCALAR mach_number,                                                         \
        const ANGLES_T* const aerodynamic_angles,                                         \
        const RATES_T* const dimensionless_body_rates,                                    \
        RESULT_T* const out_result                                                        \
    )                                                                                     \
    {                                                                                     \
        /* Keep the direct evaluator as the sole composition implementation. */           \
        return bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_##SUFFIX(   \
            context,                                                                      \
            mach_number,                                                                  \
            aerodynamic_angles,                                                           \
            dimensionless_body_rates,                                                     \
            out_result                                                                    \
        );                                                                                \
    }                                                                                     \
                                                                                          \
                                                                                          \
    bbtc_status_e                                                                         \
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_##SUFFIX(         \
        const COMPOSITION_T* const composition,                                           \
        PROVIDER_T* const out_provider                                                    \
    )                                                                                     \
    {                                                                                     \
        if (out_provider == NULL)                                                         \
            return BBTC_STATUS_INVALID_ARGUMENT;                                          \
                                                                                          \
        *out_provider = (PROVIDER_T){0};                                                  \
                                                                                          \
        if (composition == NULL)                                                          \
            return BBTC_STATUS_INVALID_ARGUMENT;                                          \
                                                                                          \
        const bbtc_status_e status =                                                      \
            bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_##SUFFIX(      \
                composition                                                               \
            );                                                                            \
                                                                                          \
        if (status != BBTC_STATUS_SUCCESS)                                                \
            return status;                                                                \
                                                                                          \
        const PROVIDER_T provider =                                                       \
        {                                                                                 \
            .evaluate =                                                                   \
                bbtc_eb_body_rate_aerodynamic_coefficient_composition_callback_##SUFFIX,  \
            .context = composition                                                        \
        };                                                                                \
                                                                                          \
        *out_provider = provider;                                                         \
        return BBTC_STATUS_SUCCESS;                                                       \
    }


BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_COMPOSITION(
    float,
    float,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_float
)

BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_COMPOSITION(
    double,
    double,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_double
)

BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_COMPOSITION(
    long_double,
    long double,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_long_double
)

#undef BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_COMPOSITION
