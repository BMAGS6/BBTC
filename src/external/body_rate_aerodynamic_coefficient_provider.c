/**
 * @file body_rate_aerodynamic_coefficient_provider.c
 * @brief EB4.2 body-rate aerodynamic-coefficient provider dispatch and adapter.
 *
 * The implementation deliberately mirrors the architectural separation frozen
 * by the EB4.2 contract:
 *
 * - this layer validates and dispatches a dimensionless coefficient request;
 * - EB4.1 remains authoritative for constructing p-hat, q-hat, and r-hat;
 * - concrete callbacks remain authoritative for aerodynamic coefficient laws;
 * - EB3.4 remains authoritative for dimensional force/moment construction; and
 * - EB1.1 remains authoritative for rigid-body gyroscopic coupling.
 *
 * In particular, nothing here creates an aerodynamic damping law merely
 * because body-rate coordinates are now available.
 *
 * The type-independent applicability-mask check is an ordinary C helper.
 * Scalar-dependent dispatch and adapter glue are generated with the established
 * BBTC family macro pattern because the control flow must be identical while
 * each family remains genuinely native.
 */

#include <bbtc/external_ballistics/body_rate_aerodynamic_coefficient_provider.h>

#include <math.h>
#include <stddef.h>


/**
 * @brief Return whether an applicability mask contains only public BBTC bits.
 *
 * This is intentionally ordinary type-independent C rather than macro-generated
 * code. Unknown bits from a successful third-party callback are malformed
 * provider output; silently dropping them would mutate the model's metadata at
 * the dispatch boundary.
 */
static int
bbtc_eb_body_rate_aerodynamic_coefficient_applicability_is_valid(
    const bbtc_applicability_flags_t flags
)
{
    const bbtc_applicability_flags_t defined_flags =
        (bbtc_applicability_flags_t)
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
        | (bbtc_applicability_flags_t)
            BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED
        | (bbtc_applicability_flags_t)
            BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED
        | (bbtc_applicability_flags_t)
            BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN
        | (bbtc_applicability_flags_t)
            BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;

    return (flags & ~defined_flags) == (bbtc_applicability_flags_t)0;
}


#define BBTC_EB_BODY_RATE_LEGACY_CALLBACK(SUFFIX)                              \
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_legacy_callback_##SUFFIX


/**
 * @brief Define one complete native-scalar EB4.2 provider family.
 *
 * The macro is used only where the algorithm must exist independently for
 * float, double, and long double. Family-specific math functions are explicit
 * parameters so endpoint construction cannot silently cross precision families.
 *
 * The generated public dispatcher follows a strict transaction:
 *
 * 1. establish caller-visible zero output;
 * 2. validate structural arguments;
 * 3. copy request records so callbacks cannot mutate caller-owned inputs;
 * 4. classify NaN globally before infinity across all six numeric inputs;
 * 5. enforce only the already-frozen Mach/angle mathematical domains;
 * 6. canonicalize exact-zero body-rate fields in the local copy;
 * 7. invoke the callback exactly once against private zero result storage;
 * 8. validate successful coefficient/applicability output; and
 * 9. commit once.
 *
 * The generated legacy callback intentionally delegates to the sealed EB3
 * dispatcher instead of reimplementing any EB3 validation or coefficient law.
 */
#define BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_PROVIDER(            \
    SUFFIX, SCALAR, ANGLES_T, RATES_T, RESULT_T, PROVIDER_T,                  \
    LEGACY_PROVIDER_T, LEGACY_DISPATCH, ATAN2_FN, FABS_FN                    \
)                                                                             \
    static bbtc_status_e                                                      \
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_legacy_callback_##SUFFIX(\
        const void* const context,                                            \
        const SCALAR mach_number,                                             \
        const ANGLES_T* const aerodynamic_angles,                             \
        const RATES_T* const dimensionless_body_rates,                        \
        RESULT_T* const out_result                                            \
    )                                                                         \
    {                                                                         \
        if (out_result == NULL)                                               \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
                                                                              \
        *out_result = (RESULT_T){0};                                          \
                                                                              \
        if (context == NULL                                                   \
            || aerodynamic_angles == NULL                                     \
            || dimensionless_body_rates == NULL)                              \
        {                                                                     \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
        }                                                                     \
                                                                              \
        /*                                                                    \
         * The adapter exists only to bridge interface shape. Body-rate       \
         * coordinates are deliberately ignored: manufacturing a damping law  \
         * here would silently change the physical meaning of a legacy model. \
         */                                                                   \
        (void)dimensionless_body_rates;                                       \
                                                                              \
        const LEGACY_PROVIDER_T* const legacy_provider = context;             \
                                                                              \
        return LEGACY_DISPATCH(                                               \
            legacy_provider,                                                  \
            mach_number,                                                      \
            aerodynamic_angles,                                               \
            out_result                                                        \
        );                                                                    \
    }                                                                         \
                                                                              \
                                                                              \
    bbtc_status_e                                                             \
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_##SUFFIX(  \
        const LEGACY_PROVIDER_T* const legacy_provider,                       \
        PROVIDER_T* const out_provider                                        \
    )                                                                         \
    {                                                                         \
        if (out_provider == NULL)                                             \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
                                                                              \
        /*                                                                    \
         * Fail closed before inspecting the borrowed legacy descriptor.      \
         * This prevents a stale callback/context pair from surviving a       \
         * failed rebinding attempt.                                          \
         */                                                                   \
        *out_provider = (PROVIDER_T){0};                                      \
                                                                              \
        if (legacy_provider == NULL || legacy_provider->evaluate == NULL)     \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
                                                                              \
        const PROVIDER_T provider =                                           \
        {                                                                     \
            .evaluate = BBTC_EB_BODY_RATE_LEGACY_CALLBACK(SUFFIX),            \
            .context = legacy_provider                                        \
        };                                                                    \
                                                                              \
        *out_provider = provider;                                             \
        return BBTC_STATUS_SUCCESS;                                           \
    }                                                                         \
                                                                              \
                                                                              \
    bbtc_status_e                                                             \
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_##SUFFIX(     \
        const PROVIDER_T* const provider,                                     \
        const SCALAR mach_number,                                             \
        const ANGLES_T* const aerodynamic_angles,                             \
        const RATES_T* const dimensionless_body_rates,                        \
        RESULT_T* const out_result                                            \
    )                                                                         \
    {                                                                         \
        if (out_result == NULL)                                               \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
                                                                              \
        *out_result = (RESULT_T){0};                                          \
                                                                              \
        if (provider == NULL                                                  \
            || provider->evaluate == NULL                                     \
            || aerodynamic_angles == NULL                                     \
            || dimensionless_body_rates == NULL)                              \
        {                                                                     \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
        }                                                                     \
                                                                              \
        /*                                                                    \
         * Copy both records before callback execution. Besides making input  \
         * mutation impossible through these callback pointers, this isolates \
         * the callback from caller-object identity and gives us a private    \
         * place to canonicalize only the EB4.2-defined zero-rate semantics.  \
         */                                                                   \
        const ANGLES_T local_angles = *aerodynamic_angles;                    \
        RATES_T local_rates = *dimensionless_body_rates;                      \
                                                                              \
        const SCALAR request_values[] =                                       \
        {                                                                     \
            mach_number,                                                      \
            local_angles.angle_of_attack_rad,                                 \
            local_angles.sideslip_angle_rad,                                  \
            local_rates.spin_rate_parameter,                                  \
            local_rates.pitch_rate_parameter,                                 \
            local_rates.yaw_rate_parameter                                    \
        };                                                                    \
                                                                              \
        /*                                                                    \
         * NaN has global precedence across the complete request. This must   \
         * happen before any infinity/domain check so a mixed-invalid request \
         * receives one deterministic classification independent of field     \
         * ordering.                                                          \
         */                                                                   \
        for (size_t i = 0;                                                    \
             i < sizeof(request_values) / sizeof(request_values[0]);          \
             ++i)                                                             \
        {                                                                     \
            if (isnan(request_values[i]))                                     \
                return BBTC_STATUS_NAN_INPUT;                                 \
        }                                                                     \
                                                                              \
        for (size_t i = 0;                                                    \
             i < sizeof(request_values) / sizeof(request_values[0]);          \
             ++i)                                                             \
        {                                                                     \
            if (isinf(request_values[i]))                                     \
                return BBTC_STATUS_NONFINITE_INPUT;                           \
        }                                                                     \
                                                                              \
        if (mach_number < (SCALAR)0)                                          \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                \
                                                                              \
        /*                                                                    \
         * Reconstruct the same native-family branch endpoints used by the    \
         * sealed EB3 provider. M_PI is deliberately avoided because it is    \
         * nonstandard and need not have the exact family-specific rounding   \
         * established by the lower aerodynamic-angle contract.               \
         */                                                                   \
        const SCALAR pi      = FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));      \
        const SCALAR half_pi = ATAN2_FN((SCALAR)1, (SCALAR)0);                \
                                                                              \
        if (local_angles.angle_of_attack_rad < -pi                            \
            || local_angles.angle_of_attack_rad > pi)                         \
        {                                                                     \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                \
        }                                                                     \
                                                                              \
        if (local_angles.sideslip_angle_rad < -half_pi                        \
            || local_angles.sideslip_angle_rad > half_pi)                     \
        {                                                                     \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                \
        }                                                                     \
                                                                              \
        /*                                                                    \
         * Only EB4.1 body-rate zeros are canonicalized. Mach and angles are  \
         * forwarded bit-semantically as supplied so the legacy adapter can   \
         * preserve the sealed EB3 request behavior, including signed zero    \
         * on implementations that represent it.                              \
         */                                                                   \
        if (local_rates.spin_rate_parameter == (SCALAR)0)                     \
            local_rates.spin_rate_parameter = (SCALAR)0;                      \
                                                                              \
        if (local_rates.pitch_rate_parameter == (SCALAR)0)                    \
            local_rates.pitch_rate_parameter = (SCALAR)0;                     \
                                                                              \
        if (local_rates.yaw_rate_parameter == (SCALAR)0)                      \
            local_rates.yaw_rate_parameter = (SCALAR)0;                       \
                                                                              \
        RESULT_T callback_result = {0};                                       \
                                                                              \
        const bbtc_status_e callback_status = provider->evaluate(             \
            provider->context,                                                \
            mach_number,                                                      \
            &local_angles,                                                    \
            &local_rates,                                                     \
            &callback_result                                                  \
        );                                                                    \
                                                                              \
        if (callback_status != BBTC_STATUS_SUCCESS)                           \
            return callback_status;                                           \
                                                                              \
        const SCALAR coefficient_values[] =                                   \
        {                                                                     \
            callback_result.coefficients.force_x_coefficient,                 \
            callback_result.coefficients.force_y_coefficient,                 \
            callback_result.coefficients.force_z_coefficient,                 \
            callback_result.coefficients.roll_moment_coefficient,             \
            callback_result.coefficients.pitch_moment_coefficient,            \
            callback_result.coefficients.yaw_moment_coefficient               \
        };                                                                    \
                                                                              \
        /*                                                                    \
         * Successful provider output is itself an external numeric boundary. \
         * Apply the same deterministic NaN-before-infinity classification    \
         * before inspecting applicability metadata or committing anything.   \
         */                                                                   \
        for (size_t i = 0;                                                    \
             i < sizeof(coefficient_values) / sizeof(coefficient_values[0]);  \
             ++i)                                                             \
        {                                                                     \
            if (isnan(coefficient_values[i]))                                 \
                return BBTC_STATUS_NAN_INPUT;                                 \
        }                                                                     \
                                                                              \
        for (size_t i = 0;                                                    \
             i < sizeof(coefficient_values) / sizeof(coefficient_values[0]);  \
             ++i)                                                             \
        {                                                                     \
            if (isinf(coefficient_values[i]))                                 \
                return BBTC_STATUS_NONFINITE_INPUT;                           \
        }                                                                     \
                                                                              \
        if (!bbtc_eb_body_rate_aerodynamic_coefficient_applicability_is_valid(\
                callback_result.applicability_flags                           \
            ))                                                                \
        {                                                                     \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                \
        }                                                                     \
                                                                              \
        *out_result = callback_result;                                        \
        return BBTC_STATUS_SUCCESS;                                           \
    }


BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_PROVIDER(
    float,
    float,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_aerodynamic_coefficient_provider_evaluate_float,
    atan2f,
    fabsf
)

BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_PROVIDER(
    double,
    double,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_evaluate_double,
    atan2,
    fabs
)

BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_PROVIDER(
    long_double,
    long double,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double,
    atan2l,
    fabsl
)

#undef BBTC_EB_DEFINE_BODY_RATE_AERODYNAMIC_COEFFICIENT_PROVIDER
#undef BBTC_EB_BODY_RATE_LEGACY_CALLBACK
