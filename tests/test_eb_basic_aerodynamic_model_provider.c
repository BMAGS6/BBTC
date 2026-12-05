/**
 * @file
 * @brief Tests the EB3.5 adapter for the sealed EB3.3 basic model.
 *
 * The adapter is intentionally thin, so this suite focuses on the properties
 * that composition depends upon rather than re-testing every EB3.3 equation:
 *
 * - exact public binding signatures;
 * - fail-closed null/invalid-model binding;
 * - exact borrowed model pointer preservation;
 * - native float/double/long-double provider evaluation;
 * - coefficient equality with direct EB3.3 evaluation;
 * - applicability equality with direct EB3.3 evaluation;
 * - callback/output transactionality on downstream EB3.3 failure; and
 * - proof that binding validation itself invokes no aerodynamic evaluation.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


typedef bbtc_status_e
(*basic_provider_bind_float_fn)(
    const bbtc_eb_basic_aerodynamic_model_float_t*,
    bbtc_eb_aerodynamic_coefficient_provider_float_t*
);

typedef bbtc_status_e
(*basic_provider_bind_double_fn)(
    const bbtc_eb_basic_aerodynamic_model_double_t*,
    bbtc_eb_aerodynamic_coefficient_provider_double_t*
);

typedef bbtc_status_e
(*basic_provider_bind_long_double_fn)(
    const bbtc_eb_basic_aerodynamic_model_long_double_t*,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t*
);


static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_provider_bind_float,
        basic_provider_bind_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_provider_bind_double,
        basic_provider_bind_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_provider_bind_long_double,
        basic_provider_bind_long_double_fn: 1,
        default: 0
    )
);


/** @brief Construct a valid native-float adapter fixture. */
static bbtc_eb_basic_aerodynamic_model_float_t
float_model(void)
{
    const float pi = fabsf(atan2f(0.0f, -1.0f));

    return (bbtc_eb_basic_aerodynamic_model_float_t)
    {
        .zero_incidence_axial_force_coefficient = -0.25f,
        .backward_minus_forward_axial_force_coefficient = -0.75f,
        .transverse_force_slope_per_rad = 2.0f,
        .transverse_moment_slope_per_rad = -0.5f,
        .minimum_calibrated_mach = 0.5f,
        .maximum_calibrated_mach = 3.0f,
        .maximum_calibrated_incidence_rad = pi / 3.0f
    };
}


/** @brief Construct a valid native-double adapter fixture. */
static bbtc_eb_basic_aerodynamic_model_double_t
double_model(void)
{
    const double pi = fabs(atan2(0.0, -1.0));

    return (bbtc_eb_basic_aerodynamic_model_double_t)
    {
        .zero_incidence_axial_force_coefficient = -0.25,
        .backward_minus_forward_axial_force_coefficient = -0.75,
        .transverse_force_slope_per_rad = 2.0,
        .transverse_moment_slope_per_rad = -0.5,
        .minimum_calibrated_mach = 0.5,
        .maximum_calibrated_mach = 3.0,
        .maximum_calibrated_incidence_rad = pi / 3.0
    };
}


/** @brief Construct a valid native-long-double adapter fixture. */
static bbtc_eb_basic_aerodynamic_model_long_double_t
long_double_model(void)
{
    const long double pi = fabsl(atan2l(0.0L, -1.0L));

    return (bbtc_eb_basic_aerodynamic_model_long_double_t)
    {
        .zero_incidence_axial_force_coefficient = -0.25L,
        .backward_minus_forward_axial_force_coefficient = -0.75L,
        .transverse_force_slope_per_rad = 2.0L,
        .transverse_moment_slope_per_rad = -0.5L,
        .minimum_calibrated_mach = 0.5L,
        .maximum_calibrated_mach = 3.0L,
        .maximum_calibrated_incidence_rad = pi / 3.0L
    };
}


/** @brief Verify one native-double provider descriptor is exactly all-null. */
static int
provider_is_null_double(
    const bbtc_eb_aerodynamic_coefficient_provider_double_t* const provider
)
{
    return provider->evaluate == NULL && provider->context == NULL;
}


/** @brief Verify binding failures are transactional and deterministic. */
static int
test_binding_failures(void)
{
    bbtc_eb_aerodynamic_coefficient_provider_double_t provider =
    {
        .evaluate = (bbtc_eb_aerodynamic_coefficient_provider_double_fn)1,
        .context = (const void*)1
    };

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            NULL,
            &provider
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !provider_is_null_double(&provider))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_basic_aerodynamic_model_double_t valid = double_model();

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &valid,
            NULL
        ) != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_basic_aerodynamic_model_double_t invalid = valid;
    invalid.maximum_calibrated_mach = NAN;

    provider.evaluate =
        (bbtc_eb_aerodynamic_coefficient_provider_double_fn)1;
    provider.context = (const void*)1;

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &invalid,
            &provider
        ) != BBTC_STATUS_NAN_INPUT
        || !provider_is_null_double(&provider))
    {
        return EXIT_FAILURE;
    }

    invalid = valid;
    invalid.maximum_calibrated_mach =
        invalid.minimum_calibrated_mach - 0.25;

    provider.evaluate =
        (bbtc_eb_aerodynamic_coefficient_provider_double_fn)1;
    provider.context = (const void*)1;

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &invalid,
            &provider
        ) != BBTC_STATUS_INCONSISTENT_CONFIGURATION
        || !provider_is_null_double(&provider))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify the adapter preserves EB3.3 outputs exactly in every family.
 *
 * The selected Mach/incidence values deliberately lie outside calibration but
 * remain mathematically valid. This proves that applicability metadata remains
 * advisory and survives the adapter unchanged.
 */
static int
test_native_family_equivalence(void)
{
    const bbtc_eb_basic_aerodynamic_model_float_t model_f = float_model();
    const bbtc_eb_basic_aerodynamic_model_double_t model_d = double_model();
    const bbtc_eb_basic_aerodynamic_model_long_double_t model_l =
        long_double_model();

    bbtc_eb_aerodynamic_coefficient_provider_float_t provider_f = {0};
    bbtc_eb_aerodynamic_coefficient_provider_double_t provider_d = {0};
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t provider_l = {0};

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_float(
            &model_f,
            &provider_f
        ) != BBTC_STATUS_SUCCESS
        || provider_f.evaluate == NULL
        || provider_f.context != &model_f)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &model_d,
            &provider_d
        ) != BBTC_STATUS_SUCCESS
        || provider_d.evaluate == NULL
        || provider_d.context != &model_d)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_long_double(
            &model_l,
            &provider_l
        ) != BBTC_STATUS_SUCCESS
        || provider_l.evaluate == NULL
        || provider_l.context != &model_l)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_aerodynamic_angles_float_t angles_f =
    {
        .angle_of_attack_rad = 0.75f,
        .sideslip_angle_rad = 0.25f
    };

    const bbtc_eb_aerodynamic_angles_double_t angles_d =
    {
        .angle_of_attack_rad = 0.75,
        .sideslip_angle_rad = 0.25
    };

    const bbtc_eb_aerodynamic_angles_long_double_t angles_l =
    {
        .angle_of_attack_rad = 0.75L,
        .sideslip_angle_rad = 0.25L
    };

    bbtc_eb_basic_aerodynamic_result_float_t direct_f = {0};
    bbtc_eb_basic_aerodynamic_result_double_t direct_d = {0};
    bbtc_eb_basic_aerodynamic_result_long_double_t direct_l = {0};

    bbtc_eb_aerodynamic_coefficient_result_float_t adapted_f = {0};
    bbtc_eb_aerodynamic_coefficient_result_double_t adapted_d = {0};
    bbtc_eb_aerodynamic_coefficient_result_long_double_t adapted_l = {0};

    const float mach_f = 4.0f;
    const double mach_d = 4.0;
    const long double mach_l = 4.0L;

    if (bbtc_eb_basic_aerodynamic_model_evaluate_float(
            mach_f,
            &angles_f,
            &model_f,
            &direct_f
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_aerodynamic_coefficient_provider_evaluate_float(
            &provider_f,
            mach_f,
            &angles_f,
            &adapted_f
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            mach_d,
            &angles_d,
            &model_d,
            &direct_d
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider_d,
            mach_d,
            &angles_d,
            &adapted_d
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_basic_aerodynamic_model_evaluate_long_double(
            mach_l,
            &angles_l,
            &model_l,
            &direct_l
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double(
            &provider_l,
            mach_l,
            &angles_l,
            &adapted_l
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

#define SAME_COEFFICIENTS(A, B)                                               \
    ((A).force_x_coefficient == (B).force_x_coefficient                      \
        && (A).force_y_coefficient == (B).force_y_coefficient                \
        && (A).force_z_coefficient == (B).force_z_coefficient                \
        && (A).roll_moment_coefficient == (B).roll_moment_coefficient        \
        && (A).pitch_moment_coefficient == (B).pitch_moment_coefficient      \
        && (A).yaw_moment_coefficient == (B).yaw_moment_coefficient)

    const int equal =
        SAME_COEFFICIENTS(direct_f.coefficients, adapted_f.coefficients)
        && SAME_COEFFICIENTS(direct_d.coefficients, adapted_d.coefficients)
        && SAME_COEFFICIENTS(direct_l.coefficients, adapted_l.coefficients)
        && direct_f.applicability_flags == adapted_f.applicability_flags
        && direct_d.applicability_flags == adapted_d.applicability_flags
        && direct_l.applicability_flags == adapted_l.applicability_flags
        && adapted_f.applicability_flags
            == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
        && adapted_d.applicability_flags
            == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
        && adapted_l.applicability_flags
            == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;

#undef SAME_COEFFICIENTS

    return equal ? EXIT_SUCCESS : EXIT_FAILURE;
}


/**
 * @brief Verify the adapter remains fail-closed when EB3.3 evaluation fails.
 *
 * Binding succeeds because the model is valid. The later request uses NaN Mach,
 * which the generic dispatcher rejects before invoking the adapter callback.
 * A second request uses a mathematically invalid angle and is likewise rejected
 * transactionally at the generic provider boundary.
 */
static int
test_dispatch_failure_remains_zero(void)
{
    const bbtc_eb_basic_aerodynamic_model_double_t model = double_model();

    bbtc_eb_aerodynamic_coefficient_provider_double_t provider = {0};

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &model,
            &provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_aerodynamic_angles_double_t angles = {0};

    bbtc_eb_aerodynamic_coefficient_result_double_t result =
    {
        .coefficients =
        {
            .force_x_coefficient = 123.0
        },
        .applicability_flags =
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
    };

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            NAN,
            &angles,
            &result
        ) != BBTC_STATUS_NAN_INPUT)
    {
        return EXIT_FAILURE;
    }

    if (result.coefficients.force_x_coefficient != 0.0
        || result.coefficients.force_y_coefficient != 0.0
        || result.coefficients.force_z_coefficient != 0.0
        || result.coefficients.roll_moment_coefficient != 0.0
        || result.coefficients.pitch_moment_coefficient != 0.0
        || result.coefficients.yaw_moment_coefficient != 0.0
        || result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED)
    {
        return EXIT_FAILURE;
    }

    angles.angle_of_attack_rad =
        nextafter(fabs(atan2(0.0, -1.0)), INFINITY);

    result.coefficients.force_x_coefficient = 123.0;
    result.applicability_flags =
        BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            1.0,
            &angles,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    return result.coefficients.force_x_coefficient == 0.0
        && result.coefficients.force_y_coefficient == 0.0
        && result.coefficients.force_z_coefficient == 0.0
        && result.coefficients.roll_moment_coefficient == 0.0
        && result.coefficients.pitch_moment_coefficient == 0.0
        && result.coefficients.yaw_moment_coefficient == 0.0
        && result.applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED
            ? EXIT_SUCCESS
            : EXIT_FAILURE;
}


/**
 * @brief Verify genuine downstream EB3.3 numerical failures propagate intact.
 *
 * The generic coefficient-provider dispatcher rejects malformed requests
 * before invoking its callback, so NaN Mach or an out-of-domain angle cannot
 * prove that the EB3.3 adapter itself propagates evaluator failures.
 *
 * Instead, each model below is mathematically valid at binding time: all model
 * fields are finite and calibration bounds are coherent. At exact backward
 * represented flight, however, the sealed EB3.3 axial law evaluates
 *
 *     C_X = MAX + MAX * 1
 *
 * which exceeds the scalar family's finite range. EB3.3 must therefore return
 * BBTC_STATUS_NUMERICAL_FAILURE. The generic EB3.5 provider path must propagate
 * that status unchanged while leaving its caller-visible result at exact zero.
 *
 * This also verifies the behavior independently in float, double, and long
 * double rather than assuming the three native families are interchangeable.
 */
static int
test_downstream_eb33_failure_propagation(void)
{
#define TEST_NUMERICAL_FAILURE(                                                \
    SUFFIX, SCALAR, MAX_VALUE, MODEL_T, ANGLES_T, BASIC_RESULT_T,             \
    PROVIDER_T, GENERIC_RESULT_T, MODEL_FACTORY, DIRECT_EVALUATE, BIND,        \
    DISPATCH, ATAN2_FN, FABS_FN, SIGNBIT_FN                                    \
)                                                                              \
    do                                                                         \
    {                                                                          \
        MODEL_T model = MODEL_FACTORY();                                       \
                                                                               \
        model.zero_incidence_axial_force_coefficient = (MAX_VALUE);           \
        model.backward_minus_forward_axial_force_coefficient = (MAX_VALUE);    \
        model.minimum_calibrated_mach = (SCALAR)0;                             \
        model.maximum_calibrated_mach = (SCALAR)3;                             \
        model.maximum_calibrated_incidence_rad =                              \
            FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));                         \
                                                                               \
        PROVIDER_T provider = {0};                                             \
                                                                               \
        if (BIND(&model, &provider) != BBTC_STATUS_SUCCESS                    \
            || provider.evaluate == NULL                                      \
            || provider.context != &model)                                    \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        const ANGLES_T angles =                                                \
        {                                                                      \
            .angle_of_attack_rad =                                             \
                FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1)),                     \
            .sideslip_angle_rad = (SCALAR)0                                   \
        };                                                                     \
                                                                               \
        BASIC_RESULT_T direct = {0};                                           \
                                                                               \
        if (DIRECT_EVALUATE(                                                   \
                (SCALAR)1,                                                     \
                &angles,                                                       \
                &model,                                                        \
                &direct                                                        \
            ) != BBTC_STATUS_NUMERICAL_FAILURE)                               \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        GENERIC_RESULT_T adapted =                                             \
        {                                                                      \
            .coefficients =                                                    \
            {                                                                  \
                .force_x_coefficient = (SCALAR)1,                             \
                .force_y_coefficient = (SCALAR)1,                             \
                .force_z_coefficient = (SCALAR)1,                             \
                .roll_moment_coefficient = (SCALAR)1,                         \
                .pitch_moment_coefficient = (SCALAR)1,                        \
                .yaw_moment_coefficient = (SCALAR)1                           \
            },                                                                 \
            .applicability_flags =                                             \
                BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN                 \
        };                                                                     \
                                                                               \
        if (DISPATCH(                                                          \
                &provider,                                                     \
                (SCALAR)1,                                                     \
                &angles,                                                       \
                &adapted                                                       \
            ) != BBTC_STATUS_NUMERICAL_FAILURE)                               \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (adapted.coefficients.force_x_coefficient != (SCALAR)0             \
            || adapted.coefficients.force_y_coefficient != (SCALAR)0          \
            || adapted.coefficients.force_z_coefficient != (SCALAR)0          \
            || adapted.coefficients.roll_moment_coefficient != (SCALAR)0      \
            || adapted.coefficients.pitch_moment_coefficient != (SCALAR)0     \
            || adapted.coefficients.yaw_moment_coefficient != (SCALAR)0       \
            || SIGNBIT_FN(adapted.coefficients.force_x_coefficient)           \
            || SIGNBIT_FN(adapted.coefficients.force_y_coefficient)           \
            || SIGNBIT_FN(adapted.coefficients.force_z_coefficient)           \
            || SIGNBIT_FN(adapted.coefficients.roll_moment_coefficient)       \
            || SIGNBIT_FN(adapted.coefficients.pitch_moment_coefficient)      \
            || SIGNBIT_FN(adapted.coefficients.yaw_moment_coefficient)        \
            || adapted.applicability_flags                                    \
                != BBTC_APPLICABILITY_NONE_REPORTED)                          \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
    }                                                                          \
    while (0)

    TEST_NUMERICAL_FAILURE(
        float,
        float,
        FLT_MAX,
        bbtc_eb_basic_aerodynamic_model_float_t,
        bbtc_eb_aerodynamic_angles_float_t,
        bbtc_eb_basic_aerodynamic_result_float_t,
        bbtc_eb_aerodynamic_coefficient_provider_float_t,
        bbtc_eb_aerodynamic_coefficient_result_float_t,
        float_model,
        bbtc_eb_basic_aerodynamic_model_evaluate_float,
        bbtc_eb_basic_aerodynamic_model_provider_bind_float,
        bbtc_eb_aerodynamic_coefficient_provider_evaluate_float,
        atan2f,
        fabsf,
        signbit
    );

    TEST_NUMERICAL_FAILURE(
        double,
        double,
        DBL_MAX,
        bbtc_eb_basic_aerodynamic_model_double_t,
        bbtc_eb_aerodynamic_angles_double_t,
        bbtc_eb_basic_aerodynamic_result_double_t,
        bbtc_eb_aerodynamic_coefficient_provider_double_t,
        bbtc_eb_aerodynamic_coefficient_result_double_t,
        double_model,
        bbtc_eb_basic_aerodynamic_model_evaluate_double,
        bbtc_eb_basic_aerodynamic_model_provider_bind_double,
        bbtc_eb_aerodynamic_coefficient_provider_evaluate_double,
        atan2,
        fabs,
        signbit
    );

    TEST_NUMERICAL_FAILURE(
        long_double,
        long double,
        LDBL_MAX,
        bbtc_eb_basic_aerodynamic_model_long_double_t,
        bbtc_eb_aerodynamic_angles_long_double_t,
        bbtc_eb_basic_aerodynamic_result_long_double_t,
        bbtc_eb_aerodynamic_coefficient_provider_long_double_t,
        bbtc_eb_aerodynamic_coefficient_result_long_double_t,
        long_double_model,
        bbtc_eb_basic_aerodynamic_model_evaluate_long_double,
        bbtc_eb_basic_aerodynamic_model_provider_bind_long_double,
        bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double,
        atan2l,
        fabsl,
        signbit
    );

#undef TEST_NUMERICAL_FAILURE

    return EXIT_SUCCESS;
}


/** @brief Run all EB3.5 basic-model adapter tests. */
int
main(void)
{
    if (test_binding_failures() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_native_family_equivalence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_dispatch_failure_remains_zero() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_downstream_eb33_failure_propagation() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
