/**
 * @file
 * @brief Tests the accepted EB3.5 aerodynamic-coefficient provider boundary.
 *
 * This suite focuses on the generic provider abstraction rather than any
 * concrete coefficient law. It verifies:
 *
 * - exact public function signatures and declaration ordering;
 * - independent float/double/long-double dispatch;
 * - null-context support;
 * - fail-closed pointer handling;
 * - global NaN-before-infinity request precedence;
 * - Mach and aerodynamic-angle domains;
 * - exact native-family branch endpoints;
 * - exactly-once callback execution;
 * - exact-zero callback entry state;
 * - callback failure propagation without partial public output;
 * - successful coefficient NaN/infinity rejection;
 * - applicability-mask validation and preservation; and
 * - exact-zero transactional failure output.
 */

#include <bbtc/bbtc.h>

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>


typedef bbtc_status_e
(*provider_evaluate_float_fn)(
    const bbtc_eb_aerodynamic_coefficient_provider_float_t*,
    float,
    const bbtc_eb_aerodynamic_angles_float_t*,
    bbtc_eb_aerodynamic_coefficient_result_float_t*
);

typedef bbtc_status_e
(*provider_evaluate_double_fn)(
    const bbtc_eb_aerodynamic_coefficient_provider_double_t*,
    double,
    const bbtc_eb_aerodynamic_angles_double_t*,
    bbtc_eb_aerodynamic_coefficient_result_double_t*
);

typedef bbtc_status_e
(*provider_evaluate_long_double_fn)(
    const bbtc_eb_aerodynamic_coefficient_provider_long_double_t*,
    long double,
    const bbtc_eb_aerodynamic_angles_long_double_t*,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t*
);


static_assert(
    _Generic(
        &bbtc_eb_aerodynamic_coefficient_provider_evaluate_float,
        provider_evaluate_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_aerodynamic_coefficient_provider_evaluate_double,
        provider_evaluate_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double,
        provider_evaluate_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    offsetof(
        bbtc_eb_aerodynamic_coefficient_result_double_t,
        coefficients
    )
    < offsetof(
        bbtc_eb_aerodynamic_coefficient_result_double_t,
        applicability_flags
    )
);

static_assert(
    offsetof(
        bbtc_eb_aerodynamic_coefficient_provider_double_t,
        evaluate
    )
    < offsetof(
        bbtc_eb_aerodynamic_coefficient_provider_double_t,
        context
    )
);


/** @brief Return whether every native-float result field is positive zero. */
static int
result_is_zero_float(
    const bbtc_eb_aerodynamic_coefficient_result_float_t* const result
)
{
    return result->coefficients.force_x_coefficient == 0.0f
        && result->coefficients.force_y_coefficient == 0.0f
        && result->coefficients.force_z_coefficient == 0.0f
        && result->coefficients.roll_moment_coefficient == 0.0f
        && result->coefficients.pitch_moment_coefficient == 0.0f
        && result->coefficients.yaw_moment_coefficient == 0.0f
        && !signbit(result->coefficients.force_x_coefficient)
        && !signbit(result->coefficients.force_y_coefficient)
        && !signbit(result->coefficients.force_z_coefficient)
        && !signbit(result->coefficients.roll_moment_coefficient)
        && !signbit(result->coefficients.pitch_moment_coefficient)
        && !signbit(result->coefficients.yaw_moment_coefficient)
        && result->applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED;
}


/** @brief Return whether every native-double result field is positive zero. */
static int
result_is_zero_double(
    const bbtc_eb_aerodynamic_coefficient_result_double_t* const result
)
{
    return result->coefficients.force_x_coefficient == 0.0
        && result->coefficients.force_y_coefficient == 0.0
        && result->coefficients.force_z_coefficient == 0.0
        && result->coefficients.roll_moment_coefficient == 0.0
        && result->coefficients.pitch_moment_coefficient == 0.0
        && result->coefficients.yaw_moment_coefficient == 0.0
        && !signbit(result->coefficients.force_x_coefficient)
        && !signbit(result->coefficients.force_y_coefficient)
        && !signbit(result->coefficients.force_z_coefficient)
        && !signbit(result->coefficients.roll_moment_coefficient)
        && !signbit(result->coefficients.pitch_moment_coefficient)
        && !signbit(result->coefficients.yaw_moment_coefficient)
        && result->applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED;
}


/** @brief Return whether every native-long-double result field is positive zero. */
static int
result_is_zero_long_double(
    const bbtc_eb_aerodynamic_coefficient_result_long_double_t* const result
)
{
    return result->coefficients.force_x_coefficient == 0.0L
        && result->coefficients.force_y_coefficient == 0.0L
        && result->coefficients.force_z_coefficient == 0.0L
        && result->coefficients.roll_moment_coefficient == 0.0L
        && result->coefficients.pitch_moment_coefficient == 0.0L
        && result->coefficients.yaw_moment_coefficient == 0.0L
        && !signbit(result->coefficients.force_x_coefficient)
        && !signbit(result->coefficients.force_y_coefficient)
        && !signbit(result->coefficients.force_z_coefficient)
        && !signbit(result->coefficients.roll_moment_coefficient)
        && !signbit(result->coefficients.pitch_moment_coefficient)
        && !signbit(result->coefficients.yaw_moment_coefficient)
        && result->applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED;
}


/**
 * @brief Simple native-float callback whose null context is intentional.
 */
static bbtc_status_e
native_float_callback(
    const void* const context,
    const float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* const aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_float_t* const out_result
)
{
    if (context != NULL
        || !result_is_zero_float(out_result)
        || mach_number < 0.0f)
    {
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
    }

    /*
     * Successful providers must explicitly initialize every named result
     * member. The dispatcher's zero-entry state is a failure/entry guarantee,
     * not an implicit source of successful coefficient values.
     */
    out_result->coefficients.force_x_coefficient = -1.0f;
    out_result->coefficients.force_y_coefficient =
        aerodynamic_angles->sideslip_angle_rad;
    out_result->coefficients.force_z_coefficient = 0.0f;
    out_result->coefficients.roll_moment_coefficient = 0.0f;
    out_result->coefficients.pitch_moment_coefficient = 0.0f;
    out_result->coefficients.yaw_moment_coefficient = 0.0f;
    out_result->applicability_flags =
        BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;

    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Simple native-double callback whose null context is intentional.
 */
static bbtc_status_e
native_double_callback(
    const void* const context,
    const double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* const aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_double_t* const out_result
)
{
    if (context != NULL
        || !result_is_zero_double(out_result)
        || mach_number < 0.0)
    {
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
    }

    out_result->coefficients.force_x_coefficient = -2.0;
    out_result->coefficients.force_y_coefficient = 0.0;
    out_result->coefficients.force_z_coefficient =
        aerodynamic_angles->angle_of_attack_rad;
    out_result->coefficients.roll_moment_coefficient = 0.0;
    out_result->coefficients.pitch_moment_coefficient = 0.0;
    out_result->coefficients.yaw_moment_coefficient = 0.0;
    out_result->applicability_flags =
        BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED;

    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Simple native-long-double callback whose null context is intentional.
 */
static bbtc_status_e
native_long_double_callback(
    const void* const context,
    const long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* const aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t* const out_result
)
{
    if (context != NULL
        || !result_is_zero_long_double(out_result)
        || mach_number < 0.0L)
    {
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
    }

    out_result->coefficients.force_x_coefficient = -3.0L;
    out_result->coefficients.force_y_coefficient = 0.0L;
    out_result->coefficients.force_z_coefficient = 0.0L;
    out_result->coefficients.roll_moment_coefficient = 0.0L;
    out_result->coefficients.pitch_moment_coefficient =
        aerodynamic_angles->angle_of_attack_rad;
    out_result->coefficients.yaw_moment_coefficient = 0.0L;
    out_result->applicability_flags =
        BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED;

    return BBTC_STATUS_SUCCESS;
}


/** @brief Modes used by the controlled native-double test callback. */
typedef enum test_callback_mode_e
{
    TEST_CALLBACK_VALID = 0,
    TEST_CALLBACK_FAILURE = 1,
    TEST_CALLBACK_NAN = 2,
    TEST_CALLBACK_INFINITY = 3,
    TEST_CALLBACK_INVALID_APPLICABILITY = 4,
    TEST_CALLBACK_DEFINED_APPLICABILITY = 5
}
test_callback_mode_e;


/** @brief Immutable behavior selection for the controlled test callback. */
typedef struct test_callback_control_t
{
    test_callback_mode_e mode;
}
test_callback_control_t;


/*
 * These observations belong only to this single-threaded unit-test process.
 * Production provider state remains governed by the accepted reentrancy rules.
 */
static unsigned int test_callback_calls = 0U;
static int test_callback_saw_zero_entry = 0;


/** @brief Reset observations made by the controlled callback. */
static void
reset_callback_observation(void)
{
    test_callback_calls = 0U;
    test_callback_saw_zero_entry = 0;
}


/**
 * @brief Controlled callback used to exercise dispatch failure boundaries.
 *
 * The context is read-only. Invocation observations are kept separately so the
 * test does not model mutable provider context as a supported production
 * pattern.
 */
static bbtc_status_e
controlled_double_callback(
    const void* const context,
    const double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* const aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_double_t* const out_result
)
{
    const test_callback_control_t* const control = context;

    ++test_callback_calls;
    test_callback_saw_zero_entry = result_is_zero_double(out_result);

    if (control == NULL)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    out_result->coefficients.force_x_coefficient = -0.25;
    out_result->coefficients.force_y_coefficient =
        -aerodynamic_angles->sideslip_angle_rad;
    out_result->coefficients.force_z_coefficient =
        -aerodynamic_angles->angle_of_attack_rad;
    out_result->coefficients.roll_moment_coefficient = -4.0;
    out_result->coefficients.pitch_moment_coefficient = 5.0;
    out_result->coefficients.yaw_moment_coefficient = -6.0;
    out_result->applicability_flags = BBTC_APPLICABILITY_NONE_REPORTED;

    if (mach_number < 0.0)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    switch (control->mode)
    {
        case TEST_CALLBACK_VALID:
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_FAILURE:
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

        case TEST_CALLBACK_NAN:
            out_result->coefficients.pitch_moment_coefficient = NAN;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_INFINITY:
            out_result->coefficients.yaw_moment_coefficient = INFINITY;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_INVALID_APPLICABILITY:
            out_result->applicability_flags = UINT64_C(1) << 63;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_DEFINED_APPLICABILITY:
            out_result->applicability_flags =
                BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
                | BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED
                | BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED
                | BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN
                | BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;
            return BBTC_STATUS_SUCCESS;

        default:
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
    }
}


/**
 * @brief Controlled native-float callback for adversarial dispatch tests.
 *
 * This mirrors the native-double controlled callback without crossing scalar
 * families. Every successful path explicitly initializes the complete result.
 */
static bbtc_status_e
controlled_float_callback(
    const void* const context,
    const float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* const aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_float_t* const out_result
)
{
    const test_callback_control_t* const control = context;

    ++test_callback_calls;
    test_callback_saw_zero_entry = result_is_zero_float(out_result);

    if (control == NULL)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    out_result->coefficients.force_x_coefficient = -0.25f;
    out_result->coefficients.force_y_coefficient =
        -aerodynamic_angles->sideslip_angle_rad;
    out_result->coefficients.force_z_coefficient =
        -aerodynamic_angles->angle_of_attack_rad;
    out_result->coefficients.roll_moment_coefficient = -4.0f;
    out_result->coefficients.pitch_moment_coefficient = 5.0f;
    out_result->coefficients.yaw_moment_coefficient = -6.0f;
    out_result->applicability_flags = BBTC_APPLICABILITY_NONE_REPORTED;

    if (mach_number < 0.0f)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    switch (control->mode)
    {
        case TEST_CALLBACK_VALID:
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_FAILURE:
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

        case TEST_CALLBACK_NAN:
            out_result->coefficients.pitch_moment_coefficient = (float)NAN;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_INFINITY:
            out_result->coefficients.yaw_moment_coefficient = (float)INFINITY;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_INVALID_APPLICABILITY:
            out_result->applicability_flags = UINT64_C(1) << 63;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_DEFINED_APPLICABILITY:
            out_result->applicability_flags =
                BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
                | BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED
                | BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED
                | BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN
                | BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;
            return BBTC_STATUS_SUCCESS;

        default:
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
    }
}


/**
 * @brief Controlled native-long-double callback for adversarial dispatch tests.
 */
static bbtc_status_e
controlled_long_double_callback(
    const void* const context,
    const long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* const aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t* const out_result
)
{
    const test_callback_control_t* const control = context;

    ++test_callback_calls;
    test_callback_saw_zero_entry = result_is_zero_long_double(out_result);

    if (control == NULL)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    out_result->coefficients.force_x_coefficient = -0.25L;
    out_result->coefficients.force_y_coefficient =
        -aerodynamic_angles->sideslip_angle_rad;
    out_result->coefficients.force_z_coefficient =
        -aerodynamic_angles->angle_of_attack_rad;
    out_result->coefficients.roll_moment_coefficient = -4.0L;
    out_result->coefficients.pitch_moment_coefficient = 5.0L;
    out_result->coefficients.yaw_moment_coefficient = -6.0L;
    out_result->applicability_flags = BBTC_APPLICABILITY_NONE_REPORTED;

    if (mach_number < 0.0L)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    switch (control->mode)
    {
        case TEST_CALLBACK_VALID:
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_FAILURE:
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

        case TEST_CALLBACK_NAN:
            out_result->coefficients.pitch_moment_coefficient =
                (long double)NAN;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_INFINITY:
            out_result->coefficients.yaw_moment_coefficient =
                (long double)INFINITY;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_INVALID_APPLICABILITY:
            out_result->applicability_flags = UINT64_C(1) << 63;
            return BBTC_STATUS_SUCCESS;

        case TEST_CALLBACK_DEFINED_APPLICABILITY:
            out_result->applicability_flags =
                BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
                | BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED
                | BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED
                | BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN
                | BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;
            return BBTC_STATUS_SUCCESS;

        default:
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
    }
}


/** @brief Verify successful independent float/double/long-double dispatch. */
static int
test_native_family_success(void)
{
    const bbtc_eb_aerodynamic_coefficient_provider_float_t float_provider =
    {
        .evaluate = native_float_callback,
        .context = NULL
    };

    const bbtc_eb_aerodynamic_coefficient_provider_double_t double_provider =
    {
        .evaluate = native_double_callback,
        .context = NULL
    };

    const bbtc_eb_aerodynamic_coefficient_provider_long_double_t
        long_double_provider =
    {
        .evaluate = native_long_double_callback,
        .context = NULL
    };

    const bbtc_eb_aerodynamic_angles_float_t float_angles =
    {
        .angle_of_attack_rad = 0.25f,
        .sideslip_angle_rad = -0.125f
    };

    const bbtc_eb_aerodynamic_angles_double_t double_angles =
    {
        .angle_of_attack_rad = 0.5,
        .sideslip_angle_rad = -0.25
    };

    const bbtc_eb_aerodynamic_angles_long_double_t long_double_angles =
    {
        .angle_of_attack_rad = 0.75L,
        .sideslip_angle_rad = -0.375L
    };

    bbtc_eb_aerodynamic_coefficient_result_float_t float_result = {0};
    bbtc_eb_aerodynamic_coefficient_result_double_t double_result = {0};
    bbtc_eb_aerodynamic_coefficient_result_long_double_t
        long_double_result = {0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_float(
            &float_provider,
            1.0f,
            &float_angles,
            &float_result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &double_provider,
            2.0,
            &double_angles,
            &double_result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double(
            &long_double_provider,
            3.0L,
            &long_double_angles,
            &long_double_result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return float_result.coefficients.force_x_coefficient == -1.0f
        && float_result.coefficients.force_y_coefficient == -0.125f
        && float_result.applicability_flags
            == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
        && double_result.coefficients.force_x_coefficient == -2.0
        && double_result.coefficients.force_z_coefficient == 0.5
        && double_result.applicability_flags
            == BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED
        && long_double_result.coefficients.force_x_coefficient == -3.0L
        && long_double_result.coefficients.pitch_moment_coefficient == 0.75L
        && long_double_result.applicability_flags
            == BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED
            ? EXIT_SUCCESS
            : EXIT_FAILURE;
}


/** @brief Verify null handling and request diagnostic precedence. */
static int
test_request_validation_double(void)
{
    const test_callback_control_t control =
    {
        .mode = TEST_CALLBACK_VALID
    };

    const bbtc_eb_aerodynamic_coefficient_provider_double_t provider =
    {
        .evaluate = controlled_double_callback,
        .context = &control
    };

    const bbtc_eb_aerodynamic_coefficient_provider_double_t null_callback =
    {
        .evaluate = NULL,
        .context = NULL
    };

    bbtc_eb_aerodynamic_angles_double_t angles = {0};

    bbtc_eb_aerodynamic_coefficient_result_double_t result =
    {
        .coefficients =
        {
            .force_x_coefficient = 1.0
        },
        .applicability_flags =
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
    };

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            NULL,
            1.0,
            &angles,
            &result
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result.coefficients.force_x_coefficient = 1.0;

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &null_callback,
            1.0,
            &angles,
            &result
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result.coefficients.force_x_coefficient = 1.0;

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            1.0,
            NULL,
            &result
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            1.0,
            &angles,
            NULL
        ) != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    reset_callback_observation();
    angles.angle_of_attack_rad = NAN;
    angles.sideslip_angle_rad = 0.0;

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            INFINITY,
            &angles,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || test_callback_calls != 0U
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    reset_callback_observation();
    angles.angle_of_attack_rad = 0.0;
    angles.sideslip_angle_rad = INFINITY;

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            1.0,
            &angles,
            &result
        ) != BBTC_STATUS_NONFINITE_INPUT
        || test_callback_calls != 0U
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    reset_callback_observation();
    angles = (bbtc_eb_aerodynamic_angles_double_t){0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            -1.0,
            &angles,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || test_callback_calls != 0U
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Generate request-boundary tests for one additional native family.
 *
 * Double has an explicit hand-written test above. These generated float and
 * long-double tests deliberately exercise the same diagnostic ordering and
 * callback-suppression behavior without routing values through double.
 */
#define BBTC_TEST_DEFINE_REQUEST_VALIDATION(                                  \
    SUFFIX, SCALAR, PROVIDER_T, ANGLES_T, RESULT_T, CALLBACK_FN, ZERO_FN      \
)                                                                              \
    static int                                                                 \
    test_request_validation_##SUFFIX(void)                                     \
    {                                                                          \
        const test_callback_control_t control =                               \
        {                                                                      \
            .mode = TEST_CALLBACK_VALID                                        \
        };                                                                     \
                                                                               \
        const PROVIDER_T provider =                                           \
        {                                                                      \
            .evaluate = CALLBACK_FN,                                           \
            .context = &control                                                \
        };                                                                     \
                                                                               \
        const PROVIDER_T null_callback =                                      \
        {                                                                      \
            .evaluate = NULL,                                                  \
            .context = NULL                                                    \
        };                                                                     \
                                                                               \
        ANGLES_T angles = {0};                                                 \
        RESULT_T result = {0};                                                 \
                                                                               \
        result.coefficients.force_x_coefficient = (SCALAR)1;                  \
                                                                               \
        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(       \
                NULL,                                                          \
                (SCALAR)1,                                                     \
                &angles,                                                       \
                &result                                                        \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                 \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        result.coefficients.force_x_coefficient = (SCALAR)1;                  \
                                                                               \
        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(       \
                &null_callback,                                                \
                (SCALAR)1,                                                     \
                &angles,                                                       \
                &result                                                        \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                 \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        result.coefficients.force_x_coefficient = (SCALAR)1;                  \
                                                                               \
        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(       \
                &provider,                                                     \
                (SCALAR)1,                                                     \
                NULL,                                                          \
                &result                                                        \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                 \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(       \
                &provider,                                                     \
                (SCALAR)1,                                                     \
                &angles,                                                       \
                NULL                                                           \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        reset_callback_observation();                                          \
        angles.angle_of_attack_rad = (SCALAR)NAN;                             \
        angles.sideslip_angle_rad = (SCALAR)0;                                \
                                                                               \
        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(       \
                &provider,                                                     \
                (SCALAR)INFINITY,                                              \
                &angles,                                                       \
                &result                                                        \
            ) != BBTC_STATUS_NAN_INPUT                                        \
            || test_callback_calls != 0U                                      \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        reset_callback_observation();                                          \
        angles.angle_of_attack_rad = (SCALAR)0;                               \
        angles.sideslip_angle_rad = (SCALAR)INFINITY;                         \
                                                                               \
        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(       \
                &provider,                                                     \
                (SCALAR)1,                                                     \
                &angles,                                                       \
                &result                                                        \
            ) != BBTC_STATUS_NONFINITE_INPUT                                  \
            || test_callback_calls != 0U                                      \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        reset_callback_observation();                                          \
        angles = (ANGLES_T){0};                                                \
                                                                               \
        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(       \
                &provider,                                                     \
                (SCALAR)-1,                                                    \
                &angles,                                                       \
                &result                                                        \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                                   \
            || test_callback_calls != 0U                                      \
            || !ZERO_FN(&result))                                              \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_REQUEST_VALIDATION(
    float,
    float,
    bbtc_eb_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    controlled_float_callback,
    result_is_zero_float
)

BBTC_TEST_DEFINE_REQUEST_VALIDATION(
    long_double,
    long double,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    controlled_long_double_callback,
    result_is_zero_long_double
)

#undef BBTC_TEST_DEFINE_REQUEST_VALIDATION


/** @brief Verify inclusive native angle endpoints and rejection beyond them. */
static int
test_angle_domains(void)
{
    const bbtc_eb_aerodynamic_coefficient_provider_float_t float_provider =
    {
        .evaluate = native_float_callback,
        .context = NULL
    };

    const bbtc_eb_aerodynamic_coefficient_provider_long_double_t
        long_double_provider =
    {
        .evaluate = native_long_double_callback,
        .context = NULL
    };

    const float pi_f = fabsf(atan2f(0.0f, -1.0f));
    const float half_pi_f = atan2f(1.0f, 0.0f);

    bbtc_eb_aerodynamic_angles_float_t float_angles =
    {
        .angle_of_attack_rad = pi_f,
        .sideslip_angle_rad = -half_pi_f
    };

    bbtc_eb_aerodynamic_coefficient_result_float_t float_result = {0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_float(
            &float_provider,
            1.0f,
            &float_angles,
            &float_result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    float_angles.angle_of_attack_rad = nextafterf(pi_f, INFINITY);

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_float(
            &float_provider,
            1.0f,
            &float_angles,
            &float_result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_zero_float(&float_result))
    {
        return EXIT_FAILURE;
    }

    const long double pi_l = fabsl(atan2l(0.0L, -1.0L));
    const long double half_pi_l = atan2l(1.0L, 0.0L);

    bbtc_eb_aerodynamic_angles_long_double_t long_double_angles =
    {
        .angle_of_attack_rad = -pi_l,
        .sideslip_angle_rad = half_pi_l
    };

    bbtc_eb_aerodynamic_coefficient_result_long_double_t
        long_double_result = {0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double(
            &long_double_provider,
            1.0L,
            &long_double_angles,
            &long_double_result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    long_double_angles.sideslip_angle_rad =
        nextafterl(half_pi_l, INFINITY);

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double(
            &long_double_provider,
            1.0L,
            &long_double_angles,
            &long_double_result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_zero_long_double(&long_double_result))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify the angle-domain boundary in every native scalar family.
 *
 * The original endpoint test intentionally exercised different boundaries in
 * float and long double. This companion test closes the matrix: both alpha and
 * beta rejection are exercised in float, double, and long double.
 */
static int
test_additional_angle_domains(void)
{
    const bbtc_eb_aerodynamic_coefficient_provider_float_t float_provider =
    {
        .evaluate = native_float_callback,
        .context = NULL
    };

    const bbtc_eb_aerodynamic_coefficient_provider_double_t double_provider =
    {
        .evaluate = native_double_callback,
        .context = NULL
    };

    const bbtc_eb_aerodynamic_coefficient_provider_long_double_t
        long_double_provider =
    {
        .evaluate = native_long_double_callback,
        .context = NULL
    };

    const float pi_f = fabsf(atan2f(0.0f, -1.0f));
    const float half_pi_f = atan2f(1.0f, 0.0f);

    bbtc_eb_aerodynamic_angles_float_t float_angles =
    {
        .angle_of_attack_rad = 0.0f,
        .sideslip_angle_rad = nextafterf(half_pi_f, INFINITY)
    };

    bbtc_eb_aerodynamic_coefficient_result_float_t float_result = {0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_float(
            &float_provider,
            1.0f,
            &float_angles,
            &float_result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_zero_float(&float_result))
    {
        return EXIT_FAILURE;
    }

    /* Keep the value live so strict builds also prove native float pi usage. */
    if (!(pi_f > 0.0f))
        return EXIT_FAILURE;

    const double pi_d = fabs(atan2(0.0, -1.0));
    const double half_pi_d = atan2(1.0, 0.0);

    bbtc_eb_aerodynamic_angles_double_t double_angles =
    {
        .angle_of_attack_rad = pi_d,
        .sideslip_angle_rad = -half_pi_d
    };

    bbtc_eb_aerodynamic_coefficient_result_double_t double_result = {0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &double_provider,
            1.0,
            &double_angles,
            &double_result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    double_angles.angle_of_attack_rad = nextafter(pi_d, INFINITY);
    double_angles.sideslip_angle_rad = 0.0;

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &double_provider,
            1.0,
            &double_angles,
            &double_result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_zero_double(&double_result))
    {
        return EXIT_FAILURE;
    }

    double_angles.angle_of_attack_rad = 0.0;
    double_angles.sideslip_angle_rad = nextafter(half_pi_d, INFINITY);

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &double_provider,
            1.0,
            &double_angles,
            &double_result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_zero_double(&double_result))
    {
        return EXIT_FAILURE;
    }

    const long double pi_l = fabsl(atan2l(0.0L, -1.0L));
    const long double half_pi_l = atan2l(1.0L, 0.0L);

    bbtc_eb_aerodynamic_angles_long_double_t long_double_angles =
    {
        .angle_of_attack_rad = nextafterl(pi_l, INFINITY),
        .sideslip_angle_rad = 0.0L
    };

    bbtc_eb_aerodynamic_coefficient_result_long_double_t
        long_double_result = {0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double(
            &long_double_provider,
            1.0L,
            &long_double_angles,
            &long_double_result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_zero_long_double(&long_double_result))
    {
        return EXIT_FAILURE;
    }

    /* Likewise prove the long-double beta endpoint was native and finite. */
    if (!(half_pi_l > 0.0L))
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}


/**
 * @brief Verify callback transactionality and successful-output validation.
 */
static int
test_callback_result_validation_double(void)
{
    bbtc_eb_aerodynamic_angles_double_t angles =
    {
        .angle_of_attack_rad = 0.25,
        .sideslip_angle_rad = -0.125
    };

    bbtc_eb_aerodynamic_coefficient_result_double_t result = {0};

    const test_callback_mode_e modes[] =
    {
        TEST_CALLBACK_FAILURE,
        TEST_CALLBACK_NAN,
        TEST_CALLBACK_INFINITY,
        TEST_CALLBACK_INVALID_APPLICABILITY
    };

    const bbtc_status_e expected[] =
    {
        BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION,
        BBTC_STATUS_NAN_INPUT,
        BBTC_STATUS_NONFINITE_INPUT,
        BBTC_STATUS_OUTSIDE_DOMAIN
    };

    for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i)
    {
        const test_callback_control_t control =
        {
            .mode = modes[i]
        };

        const bbtc_eb_aerodynamic_coefficient_provider_double_t provider =
        {
            .evaluate = controlled_double_callback,
            .context = &control
        };

        result.coefficients.force_x_coefficient = 100.0;
        result.applicability_flags =
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;

        reset_callback_observation();

        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
                &provider,
                2.0,
                &angles,
                &result
            ) != expected[i]
            || test_callback_calls != 1U
            || !test_callback_saw_zero_entry
            || !result_is_zero_double(&result))
        {
            return EXIT_FAILURE;
        }
    }

    const test_callback_control_t valid_control =
    {
        .mode = TEST_CALLBACK_DEFINED_APPLICABILITY
    };

    const bbtc_eb_aerodynamic_coefficient_provider_double_t valid_provider =
    {
        .evaluate = controlled_double_callback,
        .context = &valid_control
    };

    reset_callback_observation();

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &valid_provider,
            2.0,
            &angles,
            &result
        ) != BBTC_STATUS_SUCCESS
        || test_callback_calls != 1U
        || !test_callback_saw_zero_entry)
    {
        return EXIT_FAILURE;
    }

    const bbtc_applicability_flags_t all_defined =
        BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
        | BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED
        | BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED
        | BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN
        | BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;

    if (result.applicability_flags != all_defined
        || result.coefficients.force_x_coefficient != -0.25
        || result.coefficients.force_y_coefficient != 0.125
        || result.coefficients.force_z_coefficient != -0.25
        || result.coefficients.roll_moment_coefficient != -4.0
        || result.coefficients.pitch_moment_coefficient != 5.0
        || result.coefficients.yaw_moment_coefficient != -6.0)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Generate callback-result validation for an additional native family.
 *
 * This verifies that failure propagation, NaN/inf output classification,
 * unknown applicability-bit rejection, exact-zero rollback, and preservation
 * of every currently defined applicability bit are not double-only behavior.
 */
#define BBTC_TEST_DEFINE_CALLBACK_RESULT_VALIDATION(                          \
    SUFFIX, SCALAR, PROVIDER_T, ANGLES_T, RESULT_T, CALLBACK_FN, ZERO_FN      \
)                                                                              \
    static int                                                                 \
    test_callback_result_validation_##SUFFIX(void)                             \
    {                                                                          \
        ANGLES_T angles =                                                      \
        {                                                                      \
            .angle_of_attack_rad = (SCALAR)0.25,                              \
            .sideslip_angle_rad = (SCALAR)-0.125                             \
        };                                                                     \
                                                                               \
        RESULT_T result = {0};                                                 \
                                                                               \
        const test_callback_mode_e modes[] =                                  \
        {                                                                      \
            TEST_CALLBACK_FAILURE,                                             \
            TEST_CALLBACK_NAN,                                                 \
            TEST_CALLBACK_INFINITY,                                            \
            TEST_CALLBACK_INVALID_APPLICABILITY                               \
        };                                                                     \
                                                                               \
        const bbtc_status_e expected[] =                                      \
        {                                                                      \
            BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION,                           \
            BBTC_STATUS_NAN_INPUT,                                             \
            BBTC_STATUS_NONFINITE_INPUT,                                       \
            BBTC_STATUS_OUTSIDE_DOMAIN                                         \
        };                                                                     \
                                                                               \
        for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i)        \
        {                                                                      \
            const test_callback_control_t control =                           \
            {                                                                  \
                .mode = modes[i]                                               \
            };                                                                 \
                                                                               \
            const PROVIDER_T provider =                                       \
            {                                                                  \
                .evaluate = CALLBACK_FN,                                       \
                .context = &control                                            \
            };                                                                 \
                                                                               \
            result.coefficients.force_x_coefficient = (SCALAR)100;            \
            result.applicability_flags =                                      \
                BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;                \
                                                                               \
            reset_callback_observation();                                      \
                                                                               \
            if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(   \
                    &provider,                                                 \
                    (SCALAR)2,                                                 \
                    &angles,                                                   \
                    &result                                                    \
                ) != expected[i]                                               \
                || test_callback_calls != 1U                                  \
                || !test_callback_saw_zero_entry                              \
                || !ZERO_FN(&result))                                          \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        const test_callback_control_t valid_control =                         \
        {                                                                      \
            .mode = TEST_CALLBACK_DEFINED_APPLICABILITY                       \
        };                                                                     \
                                                                               \
        const PROVIDER_T valid_provider =                                     \
        {                                                                      \
            .evaluate = CALLBACK_FN,                                           \
            .context = &valid_control                                          \
        };                                                                     \
                                                                               \
        reset_callback_observation();                                          \
                                                                               \
        if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(       \
                &valid_provider,                                               \
                (SCALAR)2,                                                     \
                &angles,                                                       \
                &result                                                        \
            ) != BBTC_STATUS_SUCCESS                                           \
            || test_callback_calls != 1U                                      \
            || !test_callback_saw_zero_entry)                                 \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        const bbtc_applicability_flags_t all_defined =                        \
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN                    \
            | BBTC_APPLICABILITY_MODEL_COMBINATION_UNVALIDATED                \
            | BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED              \
            | BBTC_APPLICABILITY_DATA_PROVENANCE_UNKNOWN                      \
            | BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;               \
                                                                               \
        if (result.applicability_flags != all_defined                         \
            || result.coefficients.force_x_coefficient != (SCALAR)-0.25       \
            || result.coefficients.force_y_coefficient != (SCALAR)0.125       \
            || result.coefficients.force_z_coefficient != (SCALAR)-0.25       \
            || result.coefficients.roll_moment_coefficient != (SCALAR)-4      \
            || result.coefficients.pitch_moment_coefficient != (SCALAR)5      \
            || result.coefficients.yaw_moment_coefficient != (SCALAR)-6)      \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_CALLBACK_RESULT_VALIDATION(
    float,
    float,
    bbtc_eb_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    controlled_float_callback,
    result_is_zero_float
)

BBTC_TEST_DEFINE_CALLBACK_RESULT_VALIDATION(
    long_double,
    long double,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    controlled_long_double_callback,
    result_is_zero_long_double
)

#undef BBTC_TEST_DEFINE_CALLBACK_RESULT_VALIDATION


/** @brief Run the dedicated EB3.5 generic-provider contract tests. */
int
main(void)
{
    if (test_native_family_success() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_request_validation_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_request_validation_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_request_validation_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_angle_domains() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_additional_angle_domains() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_callback_result_validation_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_callback_result_validation_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_callback_result_validation_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
