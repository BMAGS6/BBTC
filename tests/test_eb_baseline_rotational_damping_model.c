/**
 * @file
 * @brief Contract tests for the EB4.3 baseline rotational-damping model.
 *
 * The suite treats EB4.3 as both a physical model and a public API boundary.
 * It therefore tests:
 *
 * - exact public function signatures and model-member ordering;
 * - the diagonal BODY-axis equations for all three native scalar families;
 * - positive, negative, and zero derivative semantics;
 * - canonical positive-zero output for algebraically zero damping terms;
 * - inclusive Mach, incidence, and absolute-rate calibration boundaries;
 * - exact alpha = +/-pi and beta = +/-pi/2 incidence endpoints;
 * - global NaN-before-infinity diagnostic precedence;
 * - request-domain-before-configuration diagnostic precedence;
 * - distinction between OUTSIDE_DOMAIN and INCONSISTENT_CONFIGURATION;
 * - generated coefficient overflow and fail-closed output;
 * - caller-input immutability;
 * - provider binding, borrowed model identity, and fail-closed descriptors; and
 * - exact direct-evaluator/provider equivalence.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


typedef bbtc_status_e
(*damping_validate_float_fn)(
    const bbtc_eb_baseline_rotational_damping_model_float_t*
);

typedef bbtc_status_e
(*damping_validate_double_fn)(
    const bbtc_eb_baseline_rotational_damping_model_double_t*
);

typedef bbtc_status_e
(*damping_validate_long_double_fn)(
    const bbtc_eb_baseline_rotational_damping_model_long_double_t*
);

typedef bbtc_status_e
(*damping_evaluate_float_fn)(
    float,
    const bbtc_eb_aerodynamic_angles_float_t*,
    const bbtc_eb_dimensionless_body_rates_float_t*,
    const bbtc_eb_baseline_rotational_damping_model_float_t*,
    bbtc_eb_aerodynamic_coefficient_result_float_t*
);

typedef bbtc_status_e
(*damping_evaluate_double_fn)(
    double,
    const bbtc_eb_aerodynamic_angles_double_t*,
    const bbtc_eb_dimensionless_body_rates_double_t*,
    const bbtc_eb_baseline_rotational_damping_model_double_t*,
    bbtc_eb_aerodynamic_coefficient_result_double_t*
);

typedef bbtc_status_e
(*damping_evaluate_long_double_fn)(
    long double,
    const bbtc_eb_aerodynamic_angles_long_double_t*,
    const bbtc_eb_dimensionless_body_rates_long_double_t*,
    const bbtc_eb_baseline_rotational_damping_model_long_double_t*,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t*
);

typedef bbtc_status_e
(*damping_bind_float_fn)(
    const bbtc_eb_baseline_rotational_damping_model_float_t*,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t*
);

typedef bbtc_status_e
(*damping_bind_double_fn)(
    const bbtc_eb_baseline_rotational_damping_model_double_t*,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t*
);

typedef bbtc_status_e
(*damping_bind_long_double_fn)(
    const bbtc_eb_baseline_rotational_damping_model_long_double_t*,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t*
);


static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_validate_float,
        damping_validate_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_validate_double,
        damping_validate_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_validate_long_double,
        damping_validate_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_evaluate_float,
        damping_evaluate_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_evaluate_double,
        damping_evaluate_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_evaluate_long_double,
        damping_evaluate_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_provider_bind_float,
        damping_bind_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_provider_bind_double,
        damping_bind_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_baseline_rotational_damping_model_provider_bind_long_double,
        damping_bind_long_double_fn: 1,
        default: 0
    )
);


/** @brief Compile-time proof of the public model-member declaration order. */
#define BBTC_TEST_ASSERT_DAMPING_MODEL_ORDER(TYPE)                              \
    static_assert(                                                              \
        offsetof(TYPE, roll_damping_derivative)                                 \
        < offsetof(TYPE, pitch_damping_derivative)                              \
    );                                                                          \
    static_assert(                                                              \
        offsetof(TYPE, pitch_damping_derivative)                                \
        < offsetof(TYPE, yaw_damping_derivative)                                \
    );                                                                          \
    static_assert(                                                              \
        offsetof(TYPE, yaw_damping_derivative)                                  \
        < offsetof(TYPE, minimum_calibrated_mach)                               \
    );                                                                          \
    static_assert(                                                              \
        offsetof(TYPE, minimum_calibrated_mach)                                 \
        < offsetof(TYPE, maximum_calibrated_mach)                               \
    );                                                                          \
    static_assert(                                                              \
        offsetof(TYPE, maximum_calibrated_mach)                                 \
        < offsetof(TYPE, maximum_calibrated_incidence_rad)                      \
    );                                                                          \
    static_assert(                                                              \
        offsetof(TYPE, maximum_calibrated_incidence_rad)                        \
        < offsetof(TYPE, maximum_calibrated_absolute_spin_rate_parameter)       \
    );                                                                          \
    static_assert(                                                              \
        offsetof(TYPE, maximum_calibrated_absolute_spin_rate_parameter)         \
        < offsetof(TYPE, maximum_calibrated_absolute_pitch_rate_parameter)      \
    );                                                                          \
    static_assert(                                                              \
        offsetof(TYPE, maximum_calibrated_absolute_pitch_rate_parameter)        \
        < offsetof(TYPE, maximum_calibrated_absolute_yaw_rate_parameter)        \
    )


BBTC_TEST_ASSERT_DAMPING_MODEL_ORDER(
    bbtc_eb_baseline_rotational_damping_model_float_t
);
BBTC_TEST_ASSERT_DAMPING_MODEL_ORDER(
    bbtc_eb_baseline_rotational_damping_model_double_t
);
BBTC_TEST_ASSERT_DAMPING_MODEL_ORDER(
    bbtc_eb_baseline_rotational_damping_model_long_double_t
);

#undef BBTC_TEST_ASSERT_DAMPING_MODEL_ORDER


/**
 * @brief Generate the behavioral tests for one native scalar family.
 *
 * Keeping the fixtures and assertions structurally identical across all three
 * families makes precision drift conspicuous while still executing the actual
 * native public entry points.
 */
#define BBTC_TEST_DEFINE_DAMPING_FAMILY(                                        \
    SUFFIX, SCALAR, MAX_VALUE, ANGLES_T, RATES_T, MODEL_T, RESULT_T,            \
    PROVIDER_T, VALIDATE_FN, EVALUATE_FN, BIND_FN, DISPATCH_FN,                 \
    ATAN2_FN, FABS_FN, SIGNBIT_FN                                               \
)                                                                               \
    static MODEL_T                                                              \
    ordinary_model_##SUFFIX(void)                                               \
    {                                                                           \
        return (MODEL_T)                                                        \
        {                                                                       \
            .roll_damping_derivative                          = (SCALAR)-2,     \
            .pitch_damping_derivative                         = (SCALAR)-3,     \
            .yaw_damping_derivative                           = (SCALAR)-4,     \
            .minimum_calibrated_mach                          = (SCALAR)0.5,    \
            .maximum_calibrated_mach                          = (SCALAR)3,      \
            .maximum_calibrated_incidence_rad                 = (SCALAR)0.75,   \
            .maximum_calibrated_absolute_spin_rate_parameter  = (SCALAR)1,      \
            .maximum_calibrated_absolute_pitch_rate_parameter = (SCALAR)1,      \
            .maximum_calibrated_absolute_yaw_rate_parameter   = (SCALAR)1       \
        };                                                                      \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    result_is_failure_zero_##SUFFIX(                                            \
        const RESULT_T* const result                                            \
    )                                                                           \
    {                                                                           \
        return result->coefficients.force_x_coefficient      == (SCALAR)0       \
            && result->coefficients.force_y_coefficient      == (SCALAR)0       \
            && result->coefficients.force_z_coefficient      == (SCALAR)0       \
            && result->coefficients.roll_moment_coefficient  == (SCALAR)0       \
            && result->coefficients.pitch_moment_coefficient == (SCALAR)0       \
            && result->coefficients.yaw_moment_coefficient   == (SCALAR)0       \
            && !SIGNBIT_FN(result->coefficients.force_x_coefficient)            \
            && !SIGNBIT_FN(result->coefficients.force_y_coefficient)            \
            && !SIGNBIT_FN(result->coefficients.force_z_coefficient)            \
            && !SIGNBIT_FN(result->coefficients.roll_moment_coefficient)        \
            && !SIGNBIT_FN(result->coefficients.pitch_moment_coefficient)       \
            && !SIGNBIT_FN(result->coefficients.yaw_moment_coefficient)         \
            && result->applicability_flags                                      \
                == BBTC_APPLICABILITY_NONE_REPORTED;                            \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    result_equal_##SUFFIX(                                                      \
        const RESULT_T* const left,                                             \
        const RESULT_T* const right                                             \
    )                                                                           \
    {                                                                           \
        return left->coefficients.force_x_coefficient                           \
                == right->coefficients.force_x_coefficient                      \
            && left->coefficients.force_y_coefficient                           \
                == right->coefficients.force_y_coefficient                      \
            && left->coefficients.force_z_coefficient                           \
                == right->coefficients.force_z_coefficient                      \
            && left->coefficients.roll_moment_coefficient                       \
                == right->coefficients.roll_moment_coefficient                  \
            && left->coefficients.pitch_moment_coefficient                      \
                == right->coefficients.pitch_moment_coefficient                 \
            && left->coefficients.yaw_moment_coefficient                        \
                == right->coefficients.yaw_moment_coefficient                   \
            && left->applicability_flags == right->applicability_flags;         \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_nominal_##SUFFIX(void)                                                 \
    {                                                                           \
        const MODEL_T model = ordinary_model_##SUFFIX();                        \
        const ANGLES_T angles =                                                 \
        {                                                                       \
            .angle_of_attack_rad = (SCALAR)0.25,                                \
            .sideslip_angle_rad  = (SCALAR)-0.125                               \
        };                                                                      \
        const RATES_T rates =                                                   \
        {                                                                       \
            .spin_rate_parameter  = (SCALAR)0.25,                               \
            .pitch_rate_parameter = (SCALAR)-0.5,                               \
            .yaw_rate_parameter   = (SCALAR)0.125                               \
        };                                                                      \
        RESULT_T result = {0};                                                  \
                                                                                \
        if (EVALUATE_FN((SCALAR)1.5, &angles, &rates, &model, &result)          \
                != BBTC_STATUS_SUCCESS                                          \
            || result.coefficients.force_x_coefficient      != (SCALAR)0        \
            || result.coefficients.force_y_coefficient      != (SCALAR)0        \
            || result.coefficients.force_z_coefficient      != (SCALAR)0        \
            || result.coefficients.roll_moment_coefficient  != (SCALAR)-0.5     \
            || result.coefficients.pitch_moment_coefficient != (SCALAR)1.5      \
            || result.coefficients.yaw_moment_coefficient   != (SCALAR)-0.5     \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_NONE_REPORTED)                            \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        return EXIT_SUCCESS;                                                    \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_sign_and_zero_semantics_##SUFFIX(void)                                 \
    {                                                                           \
        MODEL_T model = ordinary_model_##SUFFIX();                              \
        model.roll_damping_derivative  = (SCALAR)2;                             \
        model.pitch_damping_derivative = (SCALAR)0;                             \
                                                                                \
        const ANGLES_T angles = {0};                                            \
        const RATES_T rates =                                                   \
        {                                                                       \
            .spin_rate_parameter  = (SCALAR)-0.25,                              \
            .pitch_rate_parameter = (SCALAR)(MAX_VALUE),                        \
            .yaw_rate_parameter   = (SCALAR)-0.0                                \
        };                                                                      \
        RESULT_T result = {0};                                                  \
                                                                                \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_SUCCESS                                          \
            || result.coefficients.roll_moment_coefficient  != (SCALAR)-0.5     \
            || result.coefficients.pitch_moment_coefficient != (SCALAR)0        \
            || result.coefficients.yaw_moment_coefficient   != (SCALAR)0        \
            || SIGNBIT_FN(result.coefficients.pitch_moment_coefficient)         \
            || SIGNBIT_FN(result.coefficients.yaw_moment_coefficient)           \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN)               \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        return EXIT_SUCCESS;                                                    \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_calibration_##SUFFIX(void)                                             \
    {                                                                           \
        MODEL_T model = ordinary_model_##SUFFIX();                              \
        model.minimum_calibrated_mach                          = (SCALAR)1;     \
        model.maximum_calibrated_mach                          = (SCALAR)2;     \
        model.maximum_calibrated_incidence_rad                 = (SCALAR)0.5;   \
        model.maximum_calibrated_absolute_spin_rate_parameter  = (SCALAR)0.25;  \
        model.maximum_calibrated_absolute_pitch_rate_parameter = (SCALAR)0.5;   \
        model.maximum_calibrated_absolute_yaw_rate_parameter   = (SCALAR)0.125; \
                                                                                \
        ANGLES_T angles =                                                       \
        {                                                                       \
            .angle_of_attack_rad = (SCALAR)0.5,                                 \
            .sideslip_angle_rad  = (SCALAR)0                                    \
        };                                                                      \
        RATES_T rates =                                                         \
        {                                                                       \
            .spin_rate_parameter  = (SCALAR)-0.25,                              \
            .pitch_rate_parameter = (SCALAR)0.5,                                \
            .yaw_rate_parameter   = (SCALAR)-0.125                              \
        };                                                                      \
        RESULT_T result = {0};                                                  \
                                                                                \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_SUCCESS                                          \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_NONE_REPORTED)                            \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        if (EVALUATE_FN((SCALAR)2.25, &angles, &rates, &model, &result)         \
                != BBTC_STATUS_SUCCESS                                          \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN)               \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        angles.angle_of_attack_rad = (SCALAR)0.6;                               \
        if (EVALUATE_FN((SCALAR)1.5, &angles, &rates, &model, &result)          \
                != BBTC_STATUS_SUCCESS                                          \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN)               \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        angles.angle_of_attack_rad = (SCALAR)0;                                 \
        rates.spin_rate_parameter  = (SCALAR)0.5;                               \
        if (EVALUATE_FN((SCALAR)1.5, &angles, &rates, &model, &result)          \
                != BBTC_STATUS_SUCCESS                                          \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN)               \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        return EXIT_SUCCESS;                                                    \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_incidence_endpoints_##SUFFIX(void)                                     \
    {                                                                           \
        MODEL_T model        = ordinary_model_##SUFFIX();                       \
        const SCALAR pi      = FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));        \
        const SCALAR half_pi = ATAN2_FN((SCALAR)1, (SCALAR)0);                  \
        const RATES_T rates  = {0};                                             \
        RESULT_T result      = {0};                                             \
                                                                                \
        model.maximum_calibrated_incidence_rad = pi;                            \
        ANGLES_T angles =                                                       \
        {                                                                       \
            .angle_of_attack_rad = pi,                                          \
            .sideslip_angle_rad  = (SCALAR)0                                    \
        };                                                                      \
                                                                                \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_SUCCESS                                          \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_NONE_REPORTED)                            \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        angles.angle_of_attack_rad = -pi;                                       \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_SUCCESS                                          \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_NONE_REPORTED)                            \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        model.maximum_calibrated_incidence_rad = half_pi;                       \
        angles.angle_of_attack_rad             = (SCALAR)0;                     \
        angles.sideslip_angle_rad              = half_pi;                       \
                                                                                \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_SUCCESS                                          \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_NONE_REPORTED)                            \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        angles.sideslip_angle_rad = -half_pi;                                   \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_SUCCESS                                          \
            || result.applicability_flags                                       \
                != BBTC_APPLICABILITY_NONE_REPORTED)                            \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        return EXIT_SUCCESS;                                                    \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_validation_##SUFFIX(void)                                              \
    {                                                                           \
        MODEL_T model = ordinary_model_##SUFFIX();                              \
                                                                                \
        if (VALIDATE_FN(NULL) != BBTC_STATUS_INVALID_ARGUMENT                   \
            || VALIDATE_FN(&model) != BBTC_STATUS_SUCCESS)                      \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        model.roll_damping_derivative = (SCALAR)NAN;                            \
        model.maximum_calibrated_mach = (SCALAR)INFINITY;                       \
        if (VALIDATE_FN(&model) != BBTC_STATUS_NAN_INPUT)                       \
            return EXIT_FAILURE;                                                \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        model.roll_damping_derivative = (SCALAR)INFINITY;                       \
        if (VALIDATE_FN(&model) != BBTC_STATUS_NONFINITE_INPUT)                 \
            return EXIT_FAILURE;                                                \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        model.maximum_calibrated_absolute_pitch_rate_parameter = (SCALAR)-1;    \
        if (VALIDATE_FN(&model) != BBTC_STATUS_OUTSIDE_DOMAIN)                  \
            return EXIT_FAILURE;                                                \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        model.maximum_calibrated_mach =                                         \
            model.minimum_calibrated_mach - (SCALAR)0.25;                       \
        if (VALIDATE_FN(&model) != BBTC_STATUS_INCONSISTENT_CONFIGURATION)      \
            return EXIT_FAILURE;                                                \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        model.roll_damping_derivative  = (SCALAR)2;                             \
        model.pitch_damping_derivative = (SCALAR)0;                             \
        model.yaw_damping_derivative   = (SCALAR)7;                             \
        return VALIDATE_FN(&model) == BBTC_STATUS_SUCCESS                       \
            ? EXIT_SUCCESS                                                      \
            : EXIT_FAILURE;                                                     \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_evaluator_diagnostics_##SUFFIX(void)                                   \
    {                                                                           \
        MODEL_T model   = ordinary_model_##SUFFIX();                            \
        ANGLES_T angles = {0};                                                  \
        RATES_T rates   = {0};                                                  \
        RESULT_T result =                                                       \
        {                                                                       \
            .coefficients =                                                     \
            {                                                                   \
                .force_x_coefficient      = (SCALAR)1,                          \
                .force_y_coefficient      = (SCALAR)1,                          \
                .force_z_coefficient      = (SCALAR)1,                          \
                .roll_moment_coefficient  = (SCALAR)1,                          \
                .pitch_moment_coefficient = (SCALAR)1,                          \
                .yaw_moment_coefficient   = (SCALAR)1                           \
            },                                                                  \
            .applicability_flags =                                              \
                BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN                   \
        };                                                                      \
                                                                                \
        if (EVALUATE_FN((SCALAR)1, NULL, &rates, &model, &result)               \
                != BBTC_STATUS_INVALID_ARGUMENT                                \
            || !result_is_failure_zero_##SUFFIX(&result))                      \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        model.maximum_calibrated_mach = (SCALAR)INFINITY;                       \
        if (EVALUATE_FN((SCALAR)NAN, &angles, &rates, &model, &result)          \
                != BBTC_STATUS_NAN_INPUT                                        \
            || !result_is_failure_zero_##SUFFIX(&result))                       \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        model.roll_damping_derivative = (SCALAR)NAN;                            \
        if (EVALUATE_FN(                                                        \
                (SCALAR)INFINITY, &angles, &rates, &model, &result              \
            ) != BBTC_STATUS_NAN_INPUT                                          \
            || !result_is_failure_zero_##SUFFIX(&result))                       \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        model.maximum_calibrated_mach =                                         \
            model.minimum_calibrated_mach - (SCALAR)0.25;                       \
        if (EVALUATE_FN((SCALAR)-1, &angles, &rates, &model, &result)           \
                != BBTC_STATUS_OUTSIDE_DOMAIN                                   \
            || !result_is_failure_zero_##SUFFIX(&result))                       \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        const SCALAR pi = FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));             \
        angles.angle_of_attack_rad = pi + (SCALAR)1;                            \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_OUTSIDE_DOMAIN                                   \
            || !result_is_failure_zero_##SUFFIX(&result))                       \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        angles.angle_of_attack_rad = (SCALAR)0;                                 \
        model = ordinary_model_##SUFFIX();                                      \
        model.maximum_calibrated_absolute_yaw_rate_parameter = (SCALAR)-1;      \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_OUTSIDE_DOMAIN                                   \
            || !result_is_failure_zero_##SUFFIX(&result))                       \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        model.maximum_calibrated_mach =                                         \
            model.minimum_calibrated_mach - (SCALAR)0.25;                       \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_INCONSISTENT_CONFIGURATION                       \
            || !result_is_failure_zero_##SUFFIX(&result))                       \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        return EVALUATE_FN(                                                     \
                   (SCALAR)1, &angles, &rates, &model, NULL                     \
               ) == BBTC_STATUS_INVALID_ARGUMENT                                \
            ? EXIT_SUCCESS                                                      \
            : EXIT_FAILURE;                                                     \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_overflow_##SUFFIX(void)                                                \
    {                                                                           \
        MODEL_T model = ordinary_model_##SUFFIX();                              \
        model.roll_damping_derivative = (SCALAR)(MAX_VALUE);                    \
        model.maximum_calibrated_absolute_spin_rate_parameter =                 \
            (SCALAR)(MAX_VALUE);                                                \
                                                                                \
        const ANGLES_T angles = {0};                                            \
        const RATES_T rates =                                                   \
        {                                                                       \
            .spin_rate_parameter  = (SCALAR)2,                                  \
            .pitch_rate_parameter = (SCALAR)0,                                  \
            .yaw_rate_parameter   = (SCALAR)0                                   \
        };                                                                      \
        RESULT_T result = {0};                                                  \
                                                                                \
        return EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)         \
                    == BBTC_STATUS_NUMERICAL_FAILURE                            \
                && result_is_failure_zero_##SUFFIX(&result)                     \
            ? EXIT_SUCCESS                                                      \
            : EXIT_FAILURE;                                                     \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_input_immutability_##SUFFIX(void)                                      \
    {                                                                           \
        MODEL_T model = ordinary_model_##SUFFIX();                              \
        const MODEL_T original_model = model;                                   \
        ANGLES_T angles =                                                       \
        {                                                                       \
            .angle_of_attack_rad = (SCALAR)-0.0,                                \
            .sideslip_angle_rad  = (SCALAR)-0.0                                 \
        };                                                                      \
        RATES_T rates =                                                         \
        {                                                                       \
            .spin_rate_parameter  = (SCALAR)-0.0,                               \
            .pitch_rate_parameter = (SCALAR)-0.0,                               \
            .yaw_rate_parameter   = (SCALAR)-0.0                                \
        };                                                                      \
        RESULT_T result = {0};                                                  \
                                                                                \
        if (EVALUATE_FN((SCALAR)1, &angles, &rates, &model, &result)            \
                != BBTC_STATUS_SUCCESS)                                         \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        return SIGNBIT_FN(angles.angle_of_attack_rad)                           \
                && SIGNBIT_FN(angles.sideslip_angle_rad)                        \
                && SIGNBIT_FN(rates.spin_rate_parameter)                        \
                && SIGNBIT_FN(rates.pitch_rate_parameter)                       \
                && SIGNBIT_FN(rates.yaw_rate_parameter)                         \
                && model.roll_damping_derivative                                \
                    == original_model.roll_damping_derivative                   \
                && model.pitch_damping_derivative                               \
                    == original_model.pitch_damping_derivative                  \
                && model.yaw_damping_derivative                                 \
                    == original_model.yaw_damping_derivative                    \
                && model.minimum_calibrated_mach                                \
                    == original_model.minimum_calibrated_mach                   \
                && model.maximum_calibrated_mach                                \
                    == original_model.maximum_calibrated_mach                   \
                && model.maximum_calibrated_incidence_rad                       \
                    == original_model.maximum_calibrated_incidence_rad          \
            ? EXIT_SUCCESS                                                      \
            : EXIT_FAILURE;                                                     \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_provider_##SUFFIX(void)                                                \
    {                                                                           \
        MODEL_T model = ordinary_model_##SUFFIX();                              \
        PROVIDER_T provider = {0};                                              \
                                                                                \
        if (BIND_FN(NULL, &provider) != BBTC_STATUS_INVALID_ARGUMENT            \
            || provider.evaluate != NULL || provider.context != NULL)           \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        if (BIND_FN(&model, NULL) != BBTC_STATUS_INVALID_ARGUMENT)              \
            return EXIT_FAILURE;                                                \
                                                                                \
        model.maximum_calibrated_mach = (SCALAR)NAN;                            \
        if (BIND_FN(&model, &provider) != BBTC_STATUS_NAN_INPUT                 \
            || provider.evaluate != NULL || provider.context != NULL)           \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        model = ordinary_model_##SUFFIX();                                      \
        if (BIND_FN(&model, &provider) != BBTC_STATUS_SUCCESS                   \
            || provider.evaluate == NULL || provider.context != &model)         \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        const ANGLES_T angles =                                                 \
        {                                                                       \
            .angle_of_attack_rad = (SCALAR)0.25,                                \
            .sideslip_angle_rad  = (SCALAR)-0.125                               \
        };                                                                      \
        const RATES_T rates =                                                   \
        {                                                                       \
            .spin_rate_parameter  = (SCALAR)0.25,                               \
            .pitch_rate_parameter = (SCALAR)-0.5,                               \
            .yaw_rate_parameter   = (SCALAR)0.125                               \
        };                                                                      \
        RESULT_T direct     = {0};                                              \
        RESULT_T dispatched = {0};                                              \
                                                                                \
        if (EVALUATE_FN((SCALAR)1.5, &angles, &rates, &model, &direct)          \
                != BBTC_STATUS_SUCCESS                                          \
            || DISPATCH_FN(                                                     \
                &provider,                                                      \
                (SCALAR)1.5,                                                    \
                &angles,                                                        \
                &rates,                                                         \
                &dispatched                                                     \
            ) != BBTC_STATUS_SUCCESS                                            \
            || !result_equal_##SUFFIX(&direct, &dispatched))                    \
        {                                                                       \
            return EXIT_FAILURE;                                                \
        }                                                                       \
                                                                                \
        return EXIT_SUCCESS;                                                    \
    }                                                                           \
                                                                                \
                                                                                \
    static int                                                                  \
    test_family_##SUFFIX(void)                                                  \
    {                                                                           \
        if (test_nominal_##SUFFIX() != EXIT_SUCCESS)                            \
            return EXIT_FAILURE;                                                \
        if (test_sign_and_zero_semantics_##SUFFIX() != EXIT_SUCCESS)            \
            return EXIT_FAILURE;                                                \
        if (test_calibration_##SUFFIX() != EXIT_SUCCESS)                        \
            return EXIT_FAILURE;                                                \
        if (test_incidence_endpoints_##SUFFIX() != EXIT_SUCCESS)                \
            return EXIT_FAILURE;                                                \
        if (test_validation_##SUFFIX() != EXIT_SUCCESS)                         \
            return EXIT_FAILURE;                                                \
        if (test_evaluator_diagnostics_##SUFFIX() != EXIT_SUCCESS)              \
            return EXIT_FAILURE;                                                \
        if (test_overflow_##SUFFIX() != EXIT_SUCCESS)                           \
            return EXIT_FAILURE;                                                \
        if (test_input_immutability_##SUFFIX() != EXIT_SUCCESS)                 \
            return EXIT_FAILURE;                                                \
        return test_provider_##SUFFIX();                                        \
    }


BBTC_TEST_DEFINE_DAMPING_FAMILY(
    float,
    float,
    FLT_MAX,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_baseline_rotational_damping_model_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_baseline_rotational_damping_model_validate_float,
    bbtc_eb_baseline_rotational_damping_model_evaluate_float,
    bbtc_eb_baseline_rotational_damping_model_provider_bind_float,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_float,
    atan2f,
    fabsf,
    signbit
)

BBTC_TEST_DEFINE_DAMPING_FAMILY(
    double,
    double,
    DBL_MAX,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_baseline_rotational_damping_model_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
    bbtc_eb_baseline_rotational_damping_model_validate_double,
    bbtc_eb_baseline_rotational_damping_model_evaluate_double,
    bbtc_eb_baseline_rotational_damping_model_provider_bind_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_double,
    atan2,
    fabs,
    signbit
)

BBTC_TEST_DEFINE_DAMPING_FAMILY(
    long_double,
    long double,
    LDBL_MAX,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_baseline_rotational_damping_model_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_baseline_rotational_damping_model_validate_long_double,
    bbtc_eb_baseline_rotational_damping_model_evaluate_long_double,
    bbtc_eb_baseline_rotational_damping_model_provider_bind_long_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_long_double,
    atan2l,
    fabsl,
    signbit
)

#undef BBTC_TEST_DEFINE_DAMPING_FAMILY


/** @brief Run the complete EB4.3 direct-model and provider-adapter suite. */
int main(void)
{
    if (test_family_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_family_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_family_long_double();
}
