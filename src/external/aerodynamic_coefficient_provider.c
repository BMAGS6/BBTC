/**
 * @file
 * @brief Fail-closed EB3.5 aerodynamic-coefficient provider dispatch.
 *
 * The dispatch layer exists so later aerodynamic composition does not need to
 * duplicate provider-boundary rules. It owns:
 *
 * - null-pointer validation;
 * - NaN-before-infinity request precedence;
 * - Mach and aerodynamic-angle mathematical domains;
 * - exact native-family pi endpoint construction;
 * - callback transactionality;
 * - successful coefficient finiteness validation; and
 * - successful applicability-mask validation.
 *
 * The concrete callback remains responsible only for its model-specific
 * coefficient law and applicability classification.
 *
 * Callback execution deliberately targets local result storage rather than the
 * caller's public output. This means a callback may partially populate its
 * result and then fail without leaking that partial state. Only a completely
 * successful and validated callback result is committed to caller storage.
 */

#include <bbtc/external_ballistics/aerodynamic_coefficient_provider.h>

#include <math.h>
#include <stddef.h>


/**
 * @brief Return whether an applicability mask contains only public BBTC bits.
 *
 * EB3.5 treats unknown bits returned by a successful third-party provider as
 * malformed provider output. Silently discarding such bits would make result
 * interpretation depend on hidden normalization at the dispatch boundary.
 */
static int
bbtc_eb_aerodynamic_coefficient_applicability_is_valid(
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


/**
 * @brief Define one complete native-scalar EB3.5 provider-dispatch family.
 *
 * The math functions are explicit macro parameters so the float path cannot
 * accidentally route endpoint construction through double and the long-double
 * path cannot silently lose precision through double intermediates.
 *
 * Request values are copied before callback execution. The public output is
 * cleared first, while callback output is written into a separate local result
 * that is validated before the single final commit.
 */
#define BBTC_EB_DEFINE_AERODYNAMIC_COEFFICIENT_PROVIDER_DISPATCH(             \
    SUFFIX, SCALAR, ANGLES_T, RESULT_T, PROVIDER_T, ATAN2_FN, FABS_FN         \
)                                                                             \
    bbtc_status_e                                                             \
    bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(              \
        const PROVIDER_T* const provider,                                     \
        const SCALAR mach_number,                                             \
        const ANGLES_T* const aerodynamic_angles,                             \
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
            || aerodynamic_angles == NULL)                                    \
        {                                                                     \
            return BBTC_STATUS_INVALID_ARGUMENT;                              \
        }                                                                     \
                                                                              \
        const ANGLES_T local_angles = *aerodynamic_angles;                    \
                                                                              \
        const SCALAR request_values[] =                                       \
        {                                                                     \
            mach_number,                                                      \
            local_angles.angle_of_attack_rad,                                 \
            local_angles.sideslip_angle_rad                                  \
        };                                                                    \
                                                                              \
        /*                                                                    \
         * NaN has global precedence across the complete numeric request.     \
         * Checking all NaNs before any infinity makes mixed-error behavior   \
         * deterministic and matches the accepted EB3.3 boundary.             \
         */                                                                    \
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
         * Construct the exact family-specific branch endpoints using the     \
         * same native operations frozen by EB3.3. M_PI is deliberately not  \
         * used because it is nonstandard and may introduce a differently     \
         * rounded representation from the lower-level aerodynamic contract.  \
         */                                                                    \
        const SCALAR pi =                                                     \
            FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));                         \
        const SCALAR half_pi =                                                \
            ATAN2_FN((SCALAR)1, (SCALAR)0);                                  \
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
         * Callback output is isolated from public caller storage. The        \
         * callback still observes the accepted exact-zero entry state, but   \
         * partial writes can never escape when the callback subsequently     \
         * reports failure or returns malformed data.                          \
         */                                                                    \
        RESULT_T callback_result = {0};                                       \
                                                                              \
        const bbtc_status_e callback_status = provider->evaluate(             \
            provider->context,                                                \
            mach_number,                                                      \
            &local_angles,                                                    \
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
         * Provider output receives the same deterministic NaN-before-inf      \
         * classification used elsewhere at BBTC public numeric boundaries.    \
         */                                                                    \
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
        if (!bbtc_eb_aerodynamic_coefficient_applicability_is_valid(         \
                callback_result.applicability_flags                           \
            ))                                                                \
        {                                                                     \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                \
        }                                                                     \
                                                                              \
        *out_result = callback_result;                                        \
        return BBTC_STATUS_SUCCESS;                                           \
    }


BBTC_EB_DEFINE_AERODYNAMIC_COEFFICIENT_PROVIDER_DISPATCH(
    float,
    float,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_aerodynamic_coefficient_provider_float_t,
    atan2f,
    fabsf
)

BBTC_EB_DEFINE_AERODYNAMIC_COEFFICIENT_PROVIDER_DISPATCH(
    double,
    double,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_double_t,
    atan2,
    fabs
)

BBTC_EB_DEFINE_AERODYNAMIC_COEFFICIENT_PROVIDER_DISPATCH(
    long_double,
    long double,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t,
    atan2l,
    fabsl
)

#undef BBTC_EB_DEFINE_AERODYNAMIC_COEFFICIENT_PROVIDER_DISPATCH
