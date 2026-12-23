/**
 * @file test_eb_body_rate_aerodynamic_coefficient_provider.c
 * @brief Adversarial tests for the EB4.2 body-rate coefficient-provider layer.
 *
 * The test treats EB4.2 as a public contract boundary rather than merely a
 * callback convenience wrapper. It verifies:
 *
 * - exact public callback, descriptor, dispatcher, and bind signatures;
 * - descriptor declaration ordering;
 * - native float/double/long-double dispatch;
 * - global NaN-before-infinity request precedence across all six scalars;
 * - sealed Mach/angle domain behavior;
 * - absence of generic finite body-rate magnitude limits;
 * - preservation of valid Mach/angle signed-zero representation where present;
 * - positive-zero canonicalization of all body-rate zero coordinates;
 * - callback exactly-once / rejected-request zero-call observability;
 * - exact-zero callback result entry state;
 * - transactional callback failure and malformed-success handling;
 * - applicability validation/preservation;
 * - input immutability; and
 * - exact legacy-provider adapter equivalence and rate independence.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>


typedef bbtc_status_e
(*body_rate_dispatch_float_fn)(
    const bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t*,
    float,
    const bbtc_eb_aerodynamic_angles_float_t*,
    const bbtc_eb_dimensionless_body_rates_float_t*,
    bbtc_eb_aerodynamic_coefficient_result_float_t*
);

typedef bbtc_status_e
(*body_rate_dispatch_double_fn)(
    const bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t*,
    double,
    const bbtc_eb_aerodynamic_angles_double_t*,
    const bbtc_eb_dimensionless_body_rates_double_t*,
    bbtc_eb_aerodynamic_coefficient_result_double_t*
);

typedef bbtc_status_e
(*body_rate_dispatch_long_double_fn)(
    const bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t*,
    long double,
    const bbtc_eb_aerodynamic_angles_long_double_t*,
    const bbtc_eb_dimensionless_body_rates_long_double_t*,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t*
);


typedef bbtc_status_e
(*body_rate_callback_float_fn)(
    const void*,
    float,
    const bbtc_eb_aerodynamic_angles_float_t*,
    const bbtc_eb_dimensionless_body_rates_float_t*,
    bbtc_eb_aerodynamic_coefficient_result_float_t*
);

typedef bbtc_status_e
(*body_rate_callback_double_fn)(
    const void*,
    double,
    const bbtc_eb_aerodynamic_angles_double_t*,
    const bbtc_eb_dimensionless_body_rates_double_t*,
    bbtc_eb_aerodynamic_coefficient_result_double_t*
);

typedef bbtc_status_e
(*body_rate_callback_long_double_fn)(
    const void*,
    long double,
    const bbtc_eb_aerodynamic_angles_long_double_t*,
    const bbtc_eb_dimensionless_body_rates_long_double_t*,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t*
);


typedef bbtc_status_e
(*body_rate_bind_legacy_float_fn)(
    const bbtc_eb_aerodynamic_coefficient_provider_float_t*,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t*
);

typedef bbtc_status_e
(*body_rate_bind_legacy_double_fn)(
    const bbtc_eb_aerodynamic_coefficient_provider_double_t*,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t*
);

typedef bbtc_status_e
(*body_rate_bind_legacy_long_double_fn)(
    const bbtc_eb_aerodynamic_coefficient_provider_long_double_t*,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t*
);


static_assert(
    _Generic(
        (bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_fn)0,
        body_rate_callback_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        (bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_fn)0,
        body_rate_callback_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        (bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_fn)0,
        body_rate_callback_long_double_fn: 1,
        default: 0
    )
);


static_assert(
    _Generic(
        &bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_float,
        body_rate_dispatch_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_double,
        body_rate_dispatch_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_long_double,
        body_rate_dispatch_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_float,
        body_rate_bind_legacy_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_double,
        body_rate_bind_legacy_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_long_double,
        body_rate_bind_legacy_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    offsetof(
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
        evaluate
    )
    < offsetof(
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
        context
    )
);

static_assert(
    offsetof(
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
        evaluate
    )
    < offsetof(
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
        context
    )
);

static_assert(
    offsetof(
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
        evaluate
    )
    < offsetof(
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
        context
    )
);


/*****************************************************************************/
/* Controlled callback observations                                          */
/*****************************************************************************/

typedef enum callback_mode_e
{
    CALLBACK_VALID = 0,
    CALLBACK_FAILURE = 1,
    CALLBACK_NAN = 2,
    CALLBACK_INFINITY = 3,
    CALLBACK_NAN_AND_INFINITY = 4,
    CALLBACK_INVALID_APPLICABILITY = 5,
    CALLBACK_DEFINED_APPLICABILITY = 6
}
callback_mode_e;


typedef struct callback_control_t
{
    callback_mode_e mode;
}
callback_control_t;


typedef struct callback_observation_t
{
    unsigned int calls;
    int saw_zero_result;
    int saw_negative_zero_mach;
    int saw_negative_zero_alpha;
    int saw_positive_zero_beta;
    int saw_positive_zero_spin;
    int saw_positive_zero_pitch;
    int saw_positive_zero_yaw;
}
callback_observation_t;


static callback_observation_t observation = {0};
static unsigned int legacy_calls = 0u;


/** @brief Reset single-threaded test-only callback observations. */
static void
reset_observation(void)
{
    observation = (callback_observation_t){0};
}


/**
 * @brief Generate exact-positive-zero result checks for one native family.
 *
 * Failure transactionality requires both numeric zero and positive sign where
 * the implementation supports signed zero.
 */
#define BBTC_TEST_DEFINE_RESULT_ZERO_CHECK(SUFFIX, RESULT_T)                  \
    static int                                                                \
    result_is_positive_zero_##SUFFIX(                                         \
        const RESULT_T* const result                                          \
    )                                                                         \
    {                                                                         \
        return result->coefficients.force_x_coefficient      == 0             \
            && result->coefficients.force_y_coefficient      == 0             \
            && result->coefficients.force_z_coefficient      == 0             \
            && result->coefficients.roll_moment_coefficient  == 0             \
            && result->coefficients.pitch_moment_coefficient == 0             \
            && result->coefficients.yaw_moment_coefficient   == 0             \
            && !signbit(result->coefficients.force_x_coefficient)             \
            && !signbit(result->coefficients.force_y_coefficient)             \
            && !signbit(result->coefficients.force_z_coefficient)             \
            && !signbit(result->coefficients.roll_moment_coefficient)         \
            && !signbit(result->coefficients.pitch_moment_coefficient)        \
            && !signbit(result->coefficients.yaw_moment_coefficient)          \
            && result->applicability_flags                                    \
                == BBTC_APPLICABILITY_NONE_REPORTED;                          \
    }


BBTC_TEST_DEFINE_RESULT_ZERO_CHECK(
    float,
    bbtc_eb_aerodynamic_coefficient_result_float_t
)

BBTC_TEST_DEFINE_RESULT_ZERO_CHECK(
    double,
    bbtc_eb_aerodynamic_coefficient_result_double_t
)

BBTC_TEST_DEFINE_RESULT_ZERO_CHECK(
    long_double,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t
)

#undef BBTC_TEST_DEFINE_RESULT_ZERO_CHECK


/**
 * @brief Generate one controlled native callback.
 *
 * The callback records exactly what crossed the public dispatch boundary before
 * producing a deliberately distinctive six-coefficient result.
 */
#define BBTC_TEST_DEFINE_CONTROLLED_CALLBACK(                                 \
    SUFFIX, SCALAR, ANGLES_T, RATES_T, RESULT_T, ZERO_FN                      \
)                                                                             \
    static bbtc_status_e                                                      \
    controlled_callback_##SUFFIX(                                             \
        const void* const context,                                            \
        const SCALAR mach_number,                                             \
        const ANGLES_T* const angles,                                         \
        const RATES_T* const rates,                                           \
        RESULT_T* const out_result                                            \
    )                                                                         \
    {                                                                         \
        const callback_control_t* const control = context;                    \
                                                                              \
        ++observation.calls;                                                  \
        observation.saw_zero_result = ZERO_FN(out_result);                    \
        observation.saw_negative_zero_mach =                                  \
            mach_number == (SCALAR)0 && signbit(mach_number);                 \
        observation.saw_negative_zero_alpha =                                 \
            angles->angle_of_attack_rad == (SCALAR)0                          \
            && signbit(angles->angle_of_attack_rad);                          \
        observation.saw_positive_zero_beta =                                  \
            angles->sideslip_angle_rad == (SCALAR)0                           \
            && !signbit(angles->sideslip_angle_rad);                          \
        observation.saw_positive_zero_spin =                                  \
            rates->spin_rate_parameter == (SCALAR)0                           \
            && !signbit(rates->spin_rate_parameter);                          \
        observation.saw_positive_zero_pitch =                                 \
            rates->pitch_rate_parameter == (SCALAR)0                          \
            && !signbit(rates->pitch_rate_parameter);                         \
        observation.saw_positive_zero_yaw =                                   \
            rates->yaw_rate_parameter == (SCALAR)0                            \
            && !signbit(rates->yaw_rate_parameter);                           \
                                                                              \
        if (control == NULL)                                                  \
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                    \
                                                                              \
        out_result->coefficients.force_x_coefficient      = (SCALAR)-0.25;    \
        out_result->coefficients.force_y_coefficient      = (SCALAR)0.5;      \
        out_result->coefficients.force_z_coefficient      = (SCALAR)-0.75;    \
        out_result->coefficients.roll_moment_coefficient  = (SCALAR)1.25;     \
        out_result->coefficients.pitch_moment_coefficient = (SCALAR)-1.5;     \
        out_result->coefficients.yaw_moment_coefficient   = (SCALAR)1.75;     \
        out_result->applicability_flags =                                     \
            BBTC_APPLICABILITY_NONE_REPORTED;                                 \
                                                                              \
        switch (control->mode)                                                \
        {                                                                     \
            case CALLBACK_VALID:                                              \
                return BBTC_STATUS_SUCCESS;                                   \
                                                                              \
            case CALLBACK_FAILURE:                                            \
                return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;               \
                                                                              \
            case CALLBACK_NAN:                                                \
                out_result->coefficients.pitch_moment_coefficient =           \
                    (SCALAR)NAN;                                              \
                return BBTC_STATUS_SUCCESS;                                   \
                                                                              \
            case CALLBACK_INFINITY:                                           \
                out_result->coefficients.yaw_moment_coefficient =             \
                    (SCALAR)INFINITY;                                         \
                return BBTC_STATUS_SUCCESS;                                   \
                                                                              \
            case CALLBACK_NAN_AND_INFINITY:                                   \
                out_result->coefficients.pitch_moment_coefficient =           \
                    (SCALAR)NAN;                                              \
                out_result->coefficients.yaw_moment_coefficient =             \
                    (SCALAR)INFINITY;                                         \
                return BBTC_STATUS_SUCCESS;                                   \
                                                                              \
            case CALLBACK_INVALID_APPLICABILITY:                              \
                out_result->applicability_flags = UINT64_C(1) << 63;          \
                return BBTC_STATUS_SUCCESS;                                   \
                                                                              \
            case CALLBACK_DEFINED_APPLICABILITY:                              \
                out_result->applicability_flags =                             \
                    BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN             \
                    | BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED        \
                    | BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED      \
                    | BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN              \
                    | BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;       \
                return BBTC_STATUS_SUCCESS;                                   \
                                                                              \
            default:                                                          \
                return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                \
        }                                                                     \
    }


BBTC_TEST_DEFINE_CONTROLLED_CALLBACK(
    float,
    float,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    result_is_positive_zero_float
)

BBTC_TEST_DEFINE_CONTROLLED_CALLBACK(
    double,
    double,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    result_is_positive_zero_double
)

BBTC_TEST_DEFINE_CONTROLLED_CALLBACK(
    long_double,
    long double,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    result_is_positive_zero_long_double
)

#undef BBTC_TEST_DEFINE_CONTROLLED_CALLBACK


/**
 * @brief Generate a callback that deliberately accepts a null context.
 *
 * EB4.2 context is borrowed model state, not a required dispatcher object.
 * A concrete provider may therefore be entirely stateless. These callbacks
 * prove that generic dispatch does not accidentally reject such providers.
 */
#define BBTC_TEST_DEFINE_NULL_CONTEXT_CALLBACK(                               \
    SUFFIX, SCALAR, ANGLES_T, RATES_T, RESULT_T                              \
)                                                                             \
    static bbtc_status_e                                                      \
    null_context_callback_##SUFFIX(                                           \
        const void* const context,                                            \
        const SCALAR mach_number,                                             \
        const ANGLES_T* const angles,                                         \
        const RATES_T* const rates,                                           \
        RESULT_T* const out_result                                            \
    )                                                                         \
    {                                                                         \
        ++observation.calls;                                                  \
                                                                              \
        if (context != NULL                                                   \
            || angles == NULL                                                 \
            || rates == NULL                                                  \
            || out_result == NULL)                                            \
        {                                                                     \
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                    \
        }                                                                     \
                                                                              \
        (void)mach_number;                                                    \
        *out_result = (RESULT_T){0};                                          \
        out_result->coefficients.force_x_coefficient = (SCALAR)0.375;        \
        return BBTC_STATUS_SUCCESS;                                           \
    }


BBTC_TEST_DEFINE_NULL_CONTEXT_CALLBACK(
    float,
    float,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t
)

BBTC_TEST_DEFINE_NULL_CONTEXT_CALLBACK(
    double,
    double,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t
)

BBTC_TEST_DEFINE_NULL_CONTEXT_CALLBACK(
    long_double,
    long double,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t
)

#undef BBTC_TEST_DEFINE_NULL_CONTEXT_CALLBACK


/**
 * @brief Generate one deterministic legacy EB3 callback.
 *
 * Its output depends on the legacy request only. This makes equality between
 * direct EB3 dispatch and EB4.2 adaptation a strong oracle: any rate dependence
 * or metadata mutation introduced by the adapter becomes immediately visible.
 */
#define BBTC_TEST_DEFINE_LEGACY_CALLBACK(SUFFIX, SCALAR, ANGLES_T, RESULT_T)              \
    static bbtc_status_e                                                                  \
    legacy_callback_##SUFFIX(                                                             \
        const void* const context,                                                        \
        const SCALAR mach_number,                                                         \
        const ANGLES_T* const angles,                                                     \
        RESULT_T* const out_result                                                        \
    )                                                                                     \
    {                                                                                     \
        ++legacy_calls;                                                                   \
                                                                                          \
        const int should_fail =                                                           \
            context == NULL ? 0 : *(const int*)context;                                   \
                                                                                          \
        out_result->coefficients.force_x_coefficient      = -mach_number;                 \
        out_result->coefficients.force_y_coefficient      =  angles->sideslip_angle_rad;  \
        out_result->coefficients.force_z_coefficient      = -angles->angle_of_attack_rad; \
        out_result->coefficients.roll_moment_coefficient  = (SCALAR)0.125;                \
        out_result->coefficients.pitch_moment_coefficient = (SCALAR)-0.25;                \
        out_result->coefficients.yaw_moment_coefficient   = (SCALAR)0.5;                  \
        out_result->applicability_flags =                                                 \
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN                                 \
          | BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN;                                   \
                                                                                          \
        return should_fail                                                                \
            ? BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                                     \
            : BBTC_STATUS_SUCCESS;                                                        \
    }


BBTC_TEST_DEFINE_LEGACY_CALLBACK(
    float,
    float,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t
)

BBTC_TEST_DEFINE_LEGACY_CALLBACK(
    double,
    double,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t
)

BBTC_TEST_DEFINE_LEGACY_CALLBACK(
    long_double,
    long double,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t
)

#undef BBTC_TEST_DEFINE_LEGACY_CALLBACK


/*****************************************************************************/
/* Native-family behavior                                                     */
/*****************************************************************************/

/**
 * @brief Generate success, request-rejection, and callback-output tests.
 *
 * The use of one macro here is intentional: these are the same contract tests
 * repeated independently against each native scalar family.
 */
#define BBTC_TEST_DEFINE_PROVIDER_FAMILY(                                      \
    SUFFIX, SCALAR, MAX_VALUE, ANGLES_T, RATES_T, RESULT_T, PROVIDER_T,        \
    CALLBACK_FN, NULL_CONTEXT_FN, DISPATCH_FN, ZERO_FN,                        \
    ATAN2_FN, FABS_FN, NEXTAFTER_FN                                            \
)                                                                              \
    static int                                                                 \
    test_success_##SUFFIX(void)                                                \
    {                                                                          \
        const callback_control_t control =                                     \
        {                                                                      \
            .mode = CALLBACK_DEFINED_APPLICABILITY                             \
        };                                                                     \
                                                                               \
        const PROVIDER_T provider =                                            \
        {                                                                      \
            .evaluate = CALLBACK_FN,                                           \
            .context  = &control                                               \
        };                                                                     \
                                                                               \
        const SCALAR negative_zero = -(SCALAR)0;                               \
        const int negative_zero_supported = signbit(negative_zero);            \
                                                                               \
        ANGLES_T angles =                                                      \
        {                                                                      \
            .angle_of_attack_rad = negative_zero,                              \
            .sideslip_angle_rad  = (SCALAR)0                                   \
        };                                                                     \
                                                                               \
        RATES_T rates =                                                        \
        {                                                                      \
            .spin_rate_parameter  = negative_zero,                             \
            .pitch_rate_parameter = (SCALAR)0,                                 \
            .yaw_rate_parameter   = negative_zero                              \
        };                                                                     \
                                                                               \
        const ANGLES_T original_angles = angles;                               \
        const RATES_T original_rates   = rates;                                \
        RESULT_T result = {0};                                                 \
                                                                               \
        reset_observation();                                                   \
                                                                               \
        if (DISPATCH_FN(&provider,                                             \
                        negative_zero,                                         \
                        &angles,                                               \
                        &rates,                                                \
                        &result                                                \
            ) != BBTC_STATUS_SUCCESS                                           \
            ||  observation.calls != 1u                                        \
            || !observation.saw_zero_result                                    \
            || !observation.saw_positive_zero_beta                             \
            || !observation.saw_positive_zero_spin                             \
            || !observation.saw_positive_zero_pitch                            \
            || !observation.saw_positive_zero_yaw)                             \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (negative_zero_supported                                            \
            && (!observation.saw_negative_zero_mach                            \
                || !observation.saw_negative_zero_alpha))                      \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        /* C signbit returns zero or an arbitrary nonzero value, NOT a      \
         * canonical Boolean. GCC may constant-fold one operand to 1 while   \
         * extracting a different nonzero sign mask from the other at -O3.   \
         * Normalize both sides before comparing their signs.                \
         */                                                                  \
        if (angles.angle_of_attack_rad                                         \
                != original_angles.angle_of_attack_rad                         \
            || angles.sideslip_angle_rad                                       \
                != original_angles.sideslip_angle_rad                          \
            || !!signbit(angles.angle_of_attack_rad)                           \
                != !!signbit(original_angles.angle_of_attack_rad)              \
            || rates.spin_rate_parameter != original_rates.spin_rate_parameter \
            || rates.pitch_rate_parameter                                      \
                != original_rates.pitch_rate_parameter                         \
            || rates.yaw_rate_parameter != original_rates.yaw_rate_parameter   \
            || !!signbit(rates.spin_rate_parameter)                            \
                != !!signbit(original_rates.spin_rate_parameter)               \
            || !!signbit(rates.yaw_rate_parameter)                              \
                != !!signbit(original_rates.yaw_rate_parameter))               \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        const bbtc_applicability_flags_t all_defined =                         \
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN                      \
            | BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED                 \
            | BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED               \
            | BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN                       \
            | BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;                \
                                                                               \
        if (result.coefficients.force_x_coefficient      != (SCALAR)-0.25      \
            || result.coefficients.force_y_coefficient   != (SCALAR)0.5        \
            || result.coefficients.force_z_coefficient   != (SCALAR)-0.75      \
            || result.coefficients.roll_moment_coefficient != (SCALAR)1.25     \
            || result.coefficients.pitch_moment_coefficient != (SCALAR)-1.5    \
            || result.coefficients.yaw_moment_coefficient != (SCALAR)1.75      \
            || result.applicability_flags != all_defined)                      \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        const PROVIDER_T original_provider = provider;                         \
        const RESULT_T first_result = result;                                  \
        reset_observation();                                                   \
                                                                               \
        if (DISPATCH_FN(&provider,                                             \
                        negative_zero,                                         \
                        &angles,                                               \
                        &rates,                                                \
                        &result                                                \
            ) != BBTC_STATUS_SUCCESS                                           \
            || observation.calls != 1u                                        \
            || provider.evaluate != original_provider.evaluate                 \
            || provider.context  != original_provider.context                  \
            || result.coefficients.force_x_coefficient                         \
                != first_result.coefficients.force_x_coefficient               \
            || result.coefficients.force_y_coefficient                         \
                != first_result.coefficients.force_y_coefficient               \
            || result.coefficients.force_z_coefficient                         \
                != first_result.coefficients.force_z_coefficient               \
            || result.coefficients.roll_moment_coefficient                     \
                != first_result.coefficients.roll_moment_coefficient           \
            || result.coefficients.pitch_moment_coefficient                    \
                != first_result.coefficients.pitch_moment_coefficient          \
            || result.coefficients.yaw_moment_coefficient                      \
                != first_result.coefficients.yaw_moment_coefficient            \
            || result.applicability_flags != first_result.applicability_flags) \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        const PROVIDER_T null_context_provider =                               \
        {                                                                      \
            .evaluate = NULL_CONTEXT_FN,                                       \
            .context  = NULL                                                   \
        };                                                                     \
        RESULT_T null_context_result = {0};                                    \
        reset_observation();                                                   \
                                                                               \
        if (DISPATCH_FN(&null_context_provider,                                \
                        (SCALAR)1,                                             \
                        &angles,                                               \
                        &rates,                                                \
                        &null_context_result                                    \
            ) != BBTC_STATUS_SUCCESS                                           \
            || observation.calls != 1u                                        \
            || null_context_result.coefficients.force_x_coefficient            \
                != (SCALAR)0.375)                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }                                                                          \
                                                                               \
                                                                               \
    static int                                                                 \
    test_request_validation_##SUFFIX(void)                                     \
    {                                                                          \
        const callback_control_t control = { .mode = CALLBACK_VALID };         \
        PROVIDER_T provider = { .evaluate = CALLBACK_FN, .context = &control };\
        ANGLES_T angles     = {0};                                             \
        RATES_T rates       = {0};                                             \
        RESULT_T result     = {0};                                             \
                                                                               \
        if (DISPATCH_FN(&provider, (SCALAR)0, &angles, &rates, NULL)           \
            != BBTC_STATUS_INVALID_ARGUMENT)                                   \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        result.coefficients.force_x_coefficient = (SCALAR)9;                   \
        result.applicability_flags =                                           \
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;                     \
                                                                               \
        if (DISPATCH_FN(NULL, (SCALAR)0, &angles, &rates, &result)             \
                != BBTC_STATUS_INVALID_ARGUMENT                                \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        PROVIDER_T null_callback_provider = provider;                          \
        null_callback_provider.evaluate = NULL;                                \
                                                                               \
        if (DISPATCH_FN(&null_callback_provider,                               \
                        (SCALAR)0,                                             \
                        &angles,                                               \
                        &rates,                                                \
                        &result                                                \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                  \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (DISPATCH_FN(&provider, (SCALAR)0, NULL, &rates, &result)           \
                != BBTC_STATUS_INVALID_ARGUMENT                                \
            || !ZERO_FN(&result)                                               \
            || DISPATCH_FN(&provider, (SCALAR)0, &angles, NULL, &result)       \
                != BBTC_STATUS_INVALID_ARGUMENT                                \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        /*                                                                    \
         * Exercise every numeric request slot independently. For the NaN     \
         * pass, another field is also infinite so each case proves the       \
         * accepted global NaN-before-infinity precedence rather than merely  \
         * NaN recognition.                                                   \
         */                                                                   \
        for (size_t field = 0; field < 6u; ++field)                           \
        {                                                                      \
            SCALAR invalid_mach = (SCALAR)INFINITY;                           \
            ANGLES_T invalid_angles = {0};                                    \
            RATES_T invalid_rates = {0};                                      \
                                                                               \
            switch (field)                                                    \
            {                                                                  \
                case 0u:                                                       \
                    invalid_mach = (SCALAR)NAN;                                \
                    invalid_rates.yaw_rate_parameter = (SCALAR)INFINITY;       \
                    break;                                                     \
                case 1u:                                                       \
                    invalid_angles.angle_of_attack_rad = (SCALAR)NAN;          \
                    break;                                                     \
                case 2u:                                                       \
                    invalid_angles.sideslip_angle_rad = (SCALAR)NAN;           \
                    break;                                                     \
                case 3u:                                                       \
                    invalid_rates.spin_rate_parameter = (SCALAR)NAN;           \
                    break;                                                     \
                case 4u:                                                       \
                    invalid_rates.pitch_rate_parameter = (SCALAR)NAN;          \
                    break;                                                     \
                case 5u:                                                       \
                    invalid_rates.yaw_rate_parameter = (SCALAR)NAN;            \
                    break;                                                     \
                default:                                                       \
                    return EXIT_FAILURE;                                       \
            }                                                                  \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (DISPATCH_FN(&provider,                                         \
                            invalid_mach,                                      \
                            &invalid_angles,                                    \
                            &invalid_rates,                                     \
                            &result                                             \
                ) != BBTC_STATUS_NAN_INPUT                                     \
                || observation.calls != 0u                                    \
                || !ZERO_FN(&result))                                          \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            invalid_mach = (SCALAR)1;                                         \
            invalid_angles = (ANGLES_T){0};                                   \
            invalid_rates = (RATES_T){0};                                     \
                                                                               \
            switch (field)                                                    \
            {                                                                  \
                case 0u: invalid_mach = (SCALAR)INFINITY; break;              \
                case 1u:                                                       \
                    invalid_angles.angle_of_attack_rad = (SCALAR)INFINITY;     \
                    break;                                                     \
                case 2u:                                                       \
                    invalid_angles.sideslip_angle_rad = (SCALAR)INFINITY;      \
                    break;                                                     \
                case 3u:                                                       \
                    invalid_rates.spin_rate_parameter = (SCALAR)INFINITY;      \
                    break;                                                     \
                case 4u:                                                       \
                    invalid_rates.pitch_rate_parameter = (SCALAR)INFINITY;     \
                    break;                                                     \
                case 5u:                                                       \
                    invalid_rates.yaw_rate_parameter = (SCALAR)INFINITY;       \
                    break;                                                     \
                default:                                                       \
                    return EXIT_FAILURE;                                       \
            }                                                                  \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (DISPATCH_FN(&provider,                                         \
                            invalid_mach,                                      \
                            &invalid_angles,                                    \
                            &invalid_rates,                                     \
                            &result                                             \
                ) != BBTC_STATUS_NONFINITE_INPUT                              \
                || observation.calls != 0u                                    \
                || !ZERO_FN(&result))                                          \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        angles = (ANGLES_T){0};                                               \
        rates  = (RATES_T){0};                                               \
        reset_observation();                                                   \
                                                                               \
        if (DISPATCH_FN(&provider,                                             \
                        (SCALAR)-1,                                            \
                        &angles,                                               \
                        &rates,                                                \
                        &result                                                \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                                    \
            || observation.calls != 0u                                        \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        const SCALAR pi = FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));           \
        const SCALAR half_pi = ATAN2_FN((SCALAR)1, (SCALAR)0);                \
        const ANGLES_T boundary_angles[] =                                    \
        {                                                                      \
            { .angle_of_attack_rad =  pi, .sideslip_angle_rad = (SCALAR)0 },  \
            { .angle_of_attack_rad = -pi, .sideslip_angle_rad = (SCALAR)0 },  \
            { .angle_of_attack_rad = (SCALAR)0, .sideslip_angle_rad = half_pi },\
            { .angle_of_attack_rad = (SCALAR)0, .sideslip_angle_rad = -half_pi }\
        };                                                                     \
                                                                               \
        for (size_t i = 0;                                                     \
             i < sizeof(boundary_angles) / sizeof(boundary_angles[0]);         \
             ++i)                                                             \
        {                                                                      \
            reset_observation();                                               \
                                                                               \
            if (DISPATCH_FN(&provider,                                         \
                            (SCALAR)1,                                         \
                            &boundary_angles[i],                                \
                            &rates,                                             \
                            &result                                             \
                ) != BBTC_STATUS_SUCCESS                                       \
                || observation.calls != 1u)                                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        const ANGLES_T outside_angles[] =                                     \
        {                                                                      \
            {                                                                 \
                .angle_of_attack_rad =                                         \
                    NEXTAFTER_FN(pi, (SCALAR)INFINITY),                        \
                .sideslip_angle_rad = (SCALAR)0                               \
            },                                                                 \
            {                                                                 \
                .angle_of_attack_rad =                                         \
                    NEXTAFTER_FN(-pi, (SCALAR)-INFINITY),                      \
                .sideslip_angle_rad = (SCALAR)0                               \
            },                                                                 \
            {                                                                 \
                .angle_of_attack_rad = (SCALAR)0,                              \
                .sideslip_angle_rad =                                          \
                    NEXTAFTER_FN(half_pi, (SCALAR)INFINITY)                    \
            },                                                                 \
            {                                                                 \
                .angle_of_attack_rad = (SCALAR)0,                              \
                .sideslip_angle_rad =                                          \
                    NEXTAFTER_FN(-half_pi, (SCALAR)-INFINITY)                  \
            }                                                                  \
        };                                                                     \
                                                                               \
        for (size_t i = 0;                                                     \
             i < sizeof(outside_angles) / sizeof(outside_angles[0]);           \
             ++i)                                                             \
        {                                                                      \
            reset_observation();                                               \
                                                                               \
            if (DISPATCH_FN(&provider,                                         \
                            (SCALAR)1,                                         \
                            &outside_angles[i],                                 \
                            &rates,                                             \
                            &result                                             \
                ) != BBTC_STATUS_OUTSIDE_DOMAIN                                \
                || observation.calls != 0u                                    \
                || !ZERO_FN(&result))                                          \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        angles = (ANGLES_T){0};                                                \
        rates  = (RATES_T)                                                     \
        {                                                                      \
            .spin_rate_parameter  = (SCALAR)(MAX_VALUE),                       \
            .pitch_rate_parameter = (SCALAR)-(MAX_VALUE),                      \
            .yaw_rate_parameter   = (SCALAR)(MAX_VALUE)                        \
        };                                                                     \
        reset_observation();                                                   \
                                                                               \
        if (DISPATCH_FN(&provider,                                             \
                        (SCALAR)1,                                             \
                        &angles,                                               \
                        &rates,                                                \
                        &result                                                \
            ) != BBTC_STATUS_SUCCESS                                           \
            || observation.calls != 1u)                                        \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }                                                                          \
                                                                               \
                                                                               \
    static int                                                                 \
    test_callback_validation_##SUFFIX(void)                                    \
    {                                                                          \
        ANGLES_T angles = {0};                                                 \
        RATES_T rates   = {0};                                                 \
        RESULT_T result = {0};                                                 \
                                                                               \
        const callback_mode_e modes[] =                                        \
        {                                                                      \
            CALLBACK_FAILURE,                                                  \
            CALLBACK_NAN,                                                      \
            CALLBACK_INFINITY,                                                 \
            CALLBACK_INVALID_APPLICABILITY                                     \
        };                                                                     \
                                                                               \
        const bbtc_status_e expected[] =                                       \
        {                                                                      \
            BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION,                           \
            BBTC_STATUS_NAN_INPUT,                                             \
            BBTC_STATUS_NONFINITE_INPUT,                                       \
            BBTC_STATUS_OUTSIDE_DOMAIN                                         \
        };                                                                     \
                                                                               \
        for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i)          \
        {                                                                      \
            const callback_control_t control = { .mode = modes[i] };           \
            const PROVIDER_T provider =                                        \
            {                                                                  \
                .evaluate = CALLBACK_FN,                                       \
                .context  = &control                                           \
            };                                                                 \
                                                                               \
            result.coefficients.force_x_coefficient = (SCALAR)9;               \
            result.applicability_flags =                                       \
                BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;                 \
            reset_observation();                                               \
                                                                               \
            if (DISPATCH_FN(&provider,                                         \
                            (SCALAR)1,                                         \
                            &angles,                                           \
                            &rates,                                            \
                            &result                                            \
                ) != expected[i]                                               \
                || observation.calls != 1u                                     \
                || !observation.saw_zero_result                                \
                || !ZERO_FN(&result))                                          \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_PROVIDER_FAMILY(
    float,
    float,
    FLT_MAX,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
    controlled_callback_float,
    null_context_callback_float,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_float,
    result_is_positive_zero_float,
    atan2f,
    fabsf,
    nextafterf
)

BBTC_TEST_DEFINE_PROVIDER_FAMILY(
    double,
    double,
    DBL_MAX,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
    controlled_callback_double,
    null_context_callback_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_double,
    result_is_positive_zero_double,
    atan2,
    fabs,
    nextafter
)

BBTC_TEST_DEFINE_PROVIDER_FAMILY(
    long_double,
    long double,
    LDBL_MAX,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
    controlled_callback_long_double,
    null_context_callback_long_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_long_double,
    result_is_positive_zero_long_double,
    atan2l,
    fabsl,
    nextafterl
)

#undef BBTC_TEST_DEFINE_PROVIDER_FAMILY


/*****************************************************************************/
/* Legacy-provider adapter                                                   */
/*****************************************************************************/

/** @brief Compare two native results field-for-field. */
#define BBTC_TEST_DEFINE_RESULT_EQUAL(SUFFIX, RESULT_T)                        \
    static int                                                                 \
    result_equal_##SUFFIX(                                                     \
        const RESULT_T* const left,                                            \
        const RESULT_T* const right                                            \
    )                                                                          \
    {                                                                          \
        return left->coefficients.force_x_coefficient                          \
                == right->coefficients.force_x_coefficient                     \
            && left->coefficients.force_y_coefficient                          \
                == right->coefficients.force_y_coefficient                     \
            && left->coefficients.force_z_coefficient                          \
                == right->coefficients.force_z_coefficient                     \
            && left->coefficients.roll_moment_coefficient                      \
                == right->coefficients.roll_moment_coefficient                 \
            && left->coefficients.pitch_moment_coefficient                     \
                == right->coefficients.pitch_moment_coefficient                \
            && left->coefficients.yaw_moment_coefficient                       \
                == right->coefficients.yaw_moment_coefficient                  \
            && left->applicability_flags == right->applicability_flags;        \
    }


BBTC_TEST_DEFINE_RESULT_EQUAL(
    float,
    bbtc_eb_aerodynamic_coefficient_result_float_t
)

BBTC_TEST_DEFINE_RESULT_EQUAL(
    double,
    bbtc_eb_aerodynamic_coefficient_result_double_t
)

BBTC_TEST_DEFINE_RESULT_EQUAL(
    long_double,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t
)

#undef BBTC_TEST_DEFINE_RESULT_EQUAL


#define BBTC_TEST_DEFINE_LEGACY_ADAPTER(                                       \
    SUFFIX, SCALAR, ANGLES_T, RATES_T, RESULT_T, LEGACY_PROVIDER_T,            \
    PROVIDER_T, LEGACY_CALLBACK, LEGACY_DISPATCH, BIND_FN, DISPATCH_FN,        \
    ZERO_FN, EQUAL_FN                                                          \
)                                                                              \
    static int                                                                 \
    test_legacy_adapter_##SUFFIX(void)                                         \
    {                                                                          \
        int sentinel = 0;                                                      \
        PROVIDER_T adapted = {0};                                              \
        adapted.context = &sentinel;                                           \
                                                                               \
        if (BIND_FN(NULL, &adapted) != BBTC_STATUS_INVALID_ARGUMENT            \
            || adapted.evaluate != NULL                                        \
            || adapted.context  != NULL)                                       \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        LEGACY_PROVIDER_T legacy =                                             \
        {                                                                      \
            .evaluate = NULL,                                                  \
            .context  = NULL                                                   \
        };                                                                     \
                                                                               \
        adapted.context = &sentinel;                                           \
                                                                               \
        if (BIND_FN(&legacy, &adapted) != BBTC_STATUS_INVALID_ARGUMENT         \
            || adapted.evaluate != NULL                                        \
            || adapted.context  != NULL)                                       \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        legacy.evaluate = LEGACY_CALLBACK;                                     \
        legacy.context  = NULL;                                                \
        legacy_calls    = 0u;                                                  \
                                                                               \
        if (BIND_FN(&legacy, NULL) != BBTC_STATUS_INVALID_ARGUMENT             \
            || legacy_calls != 0u                                              \
            || BIND_FN(&legacy, &adapted) != BBTC_STATUS_SUCCESS               \
            || legacy_calls != 0u                                              \
            || adapted.evaluate == NULL                                        \
            || adapted.context != &legacy)                                     \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        const ANGLES_T angles =                                                \
        {                                                                      \
            .angle_of_attack_rad = (SCALAR)0.25,                               \
            .sideslip_angle_rad  = (SCALAR)-0.125                              \
        };                                                                     \
                                                                               \
        const RATES_T rates_a =                                                \
        {                                                                      \
            .spin_rate_parameter  = (SCALAR)0.5,                               \
            .pitch_rate_parameter = (SCALAR)-0.25,                             \
            .yaw_rate_parameter   = (SCALAR)0.125                              \
        };                                                                     \
                                                                               \
        const RATES_T rates_b =                                                \
        {                                                                      \
            .spin_rate_parameter  = (SCALAR)-99,                               \
            .pitch_rate_parameter = (SCALAR)123,                               \
            .yaw_rate_parameter   = (SCALAR)-456                               \
        };                                                                     \
                                                                               \
        RESULT_T direct    = {0};                                              \
        RESULT_T adapted_a = {0};                                              \
        RESULT_T adapted_b = {0};                                              \
                                                                               \
        legacy_calls = 0u;                                                     \
                                                                               \
        if (LEGACY_DISPATCH(&legacy,                                           \
                            (SCALAR)1.5,                                       \
                            &angles,                                           \
                            &direct                                            \
            ) != BBTC_STATUS_SUCCESS                                           \
            || legacy_calls != 1u                                              \
            || DISPATCH_FN(&adapted,                                           \
                           (SCALAR)1.5,                                        \
                           &angles,                                            \
                           &rates_a,                                           \
                           &adapted_a                                          \
            ) != BBTC_STATUS_SUCCESS                                           \
            || legacy_calls != 2u                                              \
            || DISPATCH_FN(&adapted,                                           \
                           (SCALAR)1.5,                                        \
                           &angles,                                            \
                           &rates_b,                                           \
                           &adapted_b                                          \
            ) != BBTC_STATUS_SUCCESS                                           \
            || legacy_calls != 3u                                              \
            || !EQUAL_FN(&direct, &adapted_a)                                  \
            || !EQUAL_FN(&direct, &adapted_b))                                 \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        int should_fail  = 1;                                                  \
        legacy.context   = &should_fail;                                       \
        legacy_calls     = 0u;                                                 \
        RESULT_T failure = {0};                                                \
                                                                               \
        if (BIND_FN(&legacy, &adapted) != BBTC_STATUS_SUCCESS                  \
            || legacy_calls != 0u                                              \
            || DISPATCH_FN(&adapted,                                           \
                           (SCALAR)1.5,                                        \
                           &angles,                                            \
                           &rates_a,                                           \
                           &failure                                            \
            ) != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                       \
            || legacy_calls != 1u                                              \
            || !ZERO_FN(&failure))                                             \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_LEGACY_ADAPTER(
    float,
    float,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
    legacy_callback_float,
    bbtc_eb_aerodynamic_coefficient_provider_evaluate_float,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_float,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_float,
    result_is_positive_zero_float,
    result_equal_float
)

BBTC_TEST_DEFINE_LEGACY_ADAPTER(
    double,
    double,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
    legacy_callback_double,
    bbtc_eb_aerodynamic_coefficient_provider_evaluate_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_double,
    result_is_positive_zero_double,
    result_equal_double
)

BBTC_TEST_DEFINE_LEGACY_ADAPTER(
    long_double,
    long double,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
    legacy_callback_long_double,
    bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_long_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_long_double,
    result_is_positive_zero_long_double,
    result_equal_long_double
)

#undef BBTC_TEST_DEFINE_LEGACY_ADAPTER


/** @brief Run the complete EB4.2 provider and adapter contract suite. */
int main(void)
{
    if (test_success_float() != EXIT_SUCCESS
        || test_success_double() != EXIT_SUCCESS
        || test_success_long_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (test_request_validation_float() != EXIT_SUCCESS
        || test_request_validation_double() != EXIT_SUCCESS
        || test_request_validation_long_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (test_callback_validation_float() != EXIT_SUCCESS
        || test_callback_validation_double() != EXIT_SUCCESS
        || test_callback_validation_long_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (test_legacy_adapter_float() != EXIT_SUCCESS
        || test_legacy_adapter_double() != EXIT_SUCCESS
        || test_legacy_adapter_long_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
