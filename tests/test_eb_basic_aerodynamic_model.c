/**
 * @file
 * @brief Tests the accepted EB3.3 basic aerodynamic model contract.
 *
 * This suite intentionally verifies more than ordinary nominal evaluation.
 * EB3.3 freezes geometric invariants that must survive finite-angle operation,
 * exact branch endpoints, enormous coefficient magnitudes, calibration-domain
 * extrapolation, and all three native scalar families.
 *
 * Of particular importance are:
 *
 * - exact forward and backward axial behavior;
 * - absence of spurious transverse loads at +/-pi alpha endpoints;
 * - absence of spurious X-Z components at +/-pi/2 beta endpoints;
 * - fore-aft asymmetry through the half-incidence-square axial coordinate;
 * - axisymmetric covariance between body Y/Z force and pitch/yaw moment;
 * - cancellation-resistant tiny-incidence axial behavior;
 * - global NaN-before-infinity precedence;
 * - exact-zero transactional failure output; and
 * - independent public type/signature checks.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


typedef bbtc_status_e
(*basic_model_validate_float_fn)(
    const bbtc_eb_basic_aerodynamic_model_float_t*
);

typedef bbtc_status_e
(*basic_model_validate_double_fn)(
    const bbtc_eb_basic_aerodynamic_model_double_t*
);

typedef bbtc_status_e
(*basic_model_validate_long_double_fn)(
    const bbtc_eb_basic_aerodynamic_model_long_double_t*
);

typedef bbtc_status_e
(*basic_model_evaluate_float_fn)(
    float,
    const bbtc_eb_aerodynamic_angles_float_t*,
    const bbtc_eb_basic_aerodynamic_model_float_t*,
    bbtc_eb_basic_aerodynamic_result_float_t*
);

typedef bbtc_status_e
(*basic_model_evaluate_double_fn)(
    double,
    const bbtc_eb_aerodynamic_angles_double_t*,
    const bbtc_eb_basic_aerodynamic_model_double_t*,
    bbtc_eb_basic_aerodynamic_result_double_t*
);

typedef bbtc_status_e
(*basic_model_evaluate_long_double_fn)(
    long double,
    const bbtc_eb_aerodynamic_angles_long_double_t*,
    const bbtc_eb_basic_aerodynamic_model_long_double_t*,
    bbtc_eb_basic_aerodynamic_result_long_double_t*
);


static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_validate_float,
        basic_model_validate_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_validate_double,
        basic_model_validate_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_validate_long_double,
        basic_model_validate_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_evaluate_float,
        basic_model_evaluate_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_evaluate_double,
        basic_model_evaluate_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_basic_aerodynamic_model_evaluate_long_double,
        basic_model_evaluate_long_double_fn: 1,
        default: 0
    )
);


/** @brief Native-float comparison helper for non-exact expectations. */
static int
close_float(float actual, float expected)
{
    const float scale = fmaxf(1.0f, fabsf(expected));

    return fabsf(actual - expected)
        <= 256.0f * FLT_EPSILON * scale;
}


/** @brief Native-double comparison helper for non-exact expectations. */
static int
close_double(double actual, double expected)
{
    const double scale = fmax(1.0, fabs(expected));

    return fabs(actual - expected)
        <= 256.0 * DBL_EPSILON * scale;
}


/** @brief Native-long-double comparison helper for non-exact expectations. */
static int
close_long_double(long double actual, long double expected)
{
    const long double scale = fmaxl(1.0L, fabsl(expected));

    return fabsl(actual - expected)
        <= 256.0L * LDBL_EPSILON * scale;
}


/** @brief Construct a conventional valid native-double test model. */
static bbtc_eb_basic_aerodynamic_model_double_t
ordinary_double_model(void)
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


/** @brief Return whether every field of a native-double result is exact zero. */
static int
result_is_zero_double(const bbtc_eb_basic_aerodynamic_result_double_t* result)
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


/**
 * @brief Verify exact forward and backward axial endpoint semantics.
 *
 * The accepted model deliberately does not impose fore-aft symmetry. Exact
 * forward flow must return C_X0, while exact backward flow must differ by the
 * configured backward-minus-forward coefficient.
 */
static int
test_forward_and_backward_axial_endpoints(void)
{
    const bbtc_eb_basic_aerodynamic_model_double_t model =
        ordinary_double_model();

    bbtc_eb_basic_aerodynamic_result_double_t forward = {0};
    bbtc_eb_basic_aerodynamic_result_double_t backward = {0};

    const bbtc_eb_aerodynamic_angles_double_t forward_angles = {0};

    const bbtc_eb_aerodynamic_angles_double_t backward_angles =
    {
        .angle_of_attack_rad = fabs(atan2(0.0, -1.0)),
        .sideslip_angle_rad = 0.0
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &forward_angles,
            &model,
            &forward
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &backward_angles,
            &model,
            &backward
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return forward.coefficients.force_x_coefficient == -0.25
            && backward.coefficients.force_x_coefficient == -1.0
            && backward.coefficients.force_x_coefficient
                - forward.coefficients.force_x_coefficient == -0.75
            && forward.coefficients.force_y_coefficient == 0.0
            && forward.coefficients.force_z_coefficient == 0.0
            && backward.coefficients.force_y_coefficient == 0.0
            && backward.coefficients.force_z_coefficient == 0.0
            && backward.coefficients.pitch_moment_coefficient == 0.0
            && backward.coefficients.yaw_moment_coefficient == 0.0
            && !signbit(backward.coefficients.force_y_coefficient)
            && !signbit(backward.coefficients.force_z_coefficient)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify exact 90-degree transverse directions and the h2 = 1/2 law.
 */
static int
test_exact_transverse_endpoints(void)
{
    const double half_pi = atan2(1.0, 0.0);

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();
    model.minimum_calibrated_mach = 0.0;
    model.maximum_calibrated_mach = 10.0;
    model.maximum_calibrated_incidence_rad = fabs(atan2(0.0, -1.0));

    bbtc_eb_basic_aerodynamic_result_double_t result = {0};

    bbtc_eb_aerodynamic_angles_double_t angles =
    {
        .angle_of_attack_rad = half_pi,
        .sideslip_angle_rad = 0.0
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.coefficients.force_x_coefficient != -0.625
        || result.coefficients.force_y_coefficient != 0.0
        || result.coefficients.force_z_coefficient != -2.0
        || result.coefficients.roll_moment_coefficient != 0.0
        || result.coefficients.pitch_moment_coefficient != -0.5
        || result.coefficients.yaw_moment_coefficient != 0.0)
    {
        return EXIT_FAILURE;
    }

    angles = (bbtc_eb_aerodynamic_angles_double_t)
    {
        .angle_of_attack_rad = 0.0,
        .sideslip_angle_rad = half_pi
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.coefficients.force_x_coefficient != -0.625
        || result.coefficients.force_y_coefficient != -2.0
        || result.coefficients.force_z_coefficient != 0.0
        || result.coefficients.pitch_moment_coefficient != 0.0
        || result.coefficients.yaw_moment_coefficient != 0.5)
    {
        return EXIT_FAILURE;
    }

    angles.sideslip_angle_rad = -half_pi;

    return bbtc_eb_basic_aerodynamic_model_evaluate_double(
               1.0,
               &angles,
               &model,
               &result
           ) == BBTC_STATUS_SUCCESS
            && result.coefficients.force_y_coefficient == 2.0
            && result.coefficients.force_z_coefficient == 0.0
            && result.coefficients.pitch_moment_coefficient == 0.0
            && result.coefficients.yaw_moment_coefficient == -0.5
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify axisymmetric covariance between the two transverse body axes.
 *
 * The two represented directions have identical total incidence but are
 * rotated by 90 degrees in the body Y-Z plane. The axial coefficient must
 * remain invariant while force and moment components rotate accordingly.
 */
static int
test_axisymmetric_roll_covariance(void)
{
    const double angle = asin(0.5);

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();
    model.minimum_calibrated_mach = 0.0;
    model.maximum_calibrated_mach = 10.0;
    model.maximum_calibrated_incidence_rad = fabs(atan2(0.0, -1.0));

    const bbtc_eb_aerodynamic_angles_double_t y_direction =
    {
        .angle_of_attack_rad = 0.0,
        .sideslip_angle_rad = angle
    };

    const bbtc_eb_aerodynamic_angles_double_t z_direction =
    {
        .angle_of_attack_rad = angle,
        .sideslip_angle_rad = 0.0
    };

    bbtc_eb_basic_aerodynamic_result_double_t y_result = {0};
    bbtc_eb_basic_aerodynamic_result_double_t z_result = {0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &y_direction,
            &model,
            &y_result
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &z_direction,
            &model,
            &z_result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return close_double(
               y_result.coefficients.force_x_coefficient,
               z_result.coefficients.force_x_coefficient
           )
            && close_double(
                y_result.coefficients.force_y_coefficient,
                z_result.coefficients.force_z_coefficient
            )
            && close_double(
                y_result.coefficients.yaw_moment_coefficient,
                -z_result.coefficients.pitch_moment_coefficient
            )
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify complementary forward/rearward incidences remain distinguishable.
 */
static int
test_fore_aft_asymmetry(void)
{
    const double pi = fabs(atan2(0.0, -1.0));
    const double theta = pi / 3.0;

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();
    model.minimum_calibrated_mach = 0.0;
    model.maximum_calibrated_mach = 10.0;
    model.maximum_calibrated_incidence_rad = pi;

    const bbtc_eb_aerodynamic_angles_double_t forward_side =
    {
        .angle_of_attack_rad = theta
    };

    const bbtc_eb_aerodynamic_angles_double_t rearward_side =
    {
        .angle_of_attack_rad = pi - theta
    };

    bbtc_eb_basic_aerodynamic_result_double_t first = {0};
    bbtc_eb_basic_aerodynamic_result_double_t second = {0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &forward_side,
            &model,
            &first
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &rearward_side,
            &model,
            &second
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    /*
     * theta = 60 degrees gives h2 = 1/4.
     * pi - theta = 120 degrees gives h2 = 3/4.
     */
    return close_double(first.coefficients.force_x_coefficient, -0.4375)
            && close_double(second.coefficients.force_x_coefficient, -0.8125)
            && !close_double(
                first.coefficients.force_x_coefficient,
                second.coefficients.force_x_coefficient
            )
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify the cancellation-resistant forward h2 evaluation.
 *
 * At alpha = 1e-8, ordinary binary64 cos(alpha) can round to exactly one,
 * making naive `(1 - cos(alpha))/2` evaluate to zero. EB3.3 instead derives
 * h2 from the transverse square on the forward branch, preserving the tiny
 * represented incidence strongly enough for a large finite axial coefficient
 * multiplier to expose it.
 */
static int
test_small_incidence_cancellation_resistance(void)
{
    const bbtc_eb_aerodynamic_angles_double_t angles =
    {
        .angle_of_attack_rad = 1.0e-8,
        .sideslip_angle_rad = 0.0
    };

    const bbtc_eb_basic_aerodynamic_model_double_t model =
    {
        .zero_incidence_axial_force_coefficient = 0.0,
        .backward_minus_forward_axial_force_coefficient = 1.0e16,
        .transverse_force_slope_per_rad = 0.0,
        .transverse_moment_slope_per_rad = 0.0,
        .minimum_calibrated_mach = 0.0,
        .maximum_calibrated_mach = 10.0,
        .maximum_calibrated_incidence_rad = 1.0
    };

    bbtc_eb_basic_aerodynamic_result_double_t result = {0};

    return bbtc_eb_basic_aerodynamic_model_evaluate_double(
               1.0,
               &angles,
               &model,
               &result
           ) == BBTC_STATUS_SUCCESS
            && result.coefficients.force_x_coefficient > 0.20
            && result.coefficients.force_x_coefficient < 0.30
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify ordinary signed alpha/beta and combined-incidence coefficients.
 *
 * @details
 * These expected values were precomputed independently from the implementation
 * and are intentionally stored as decimal constants. This avoids making the
 * regression test merely duplicate the production sequence of trigonometric
 * operations.
 *
 * The four cases hold absolute incidence fixed while independently reversing
 * alpha and beta. The axial coefficient must remain unchanged, while the
 * appropriate transverse force and moment components must reverse sign.
 */
static int
test_ordinary_signed_and_combined_coefficients(void)
{
    typedef struct ordinary_case_t
    {
        double alpha;
        double beta;
        double force_x;
        double force_y;
        double force_z;
        double pitch_moment;
        double yaw_moment;
    }
    ordinary_case_t;

    const ordinary_case_t cases[] =
    {
        {
            .alpha = 0.2,
            .beta = 0.1,
            .force_x = -0.259311127299319044,
            .force_y = -0.199666833293656310,
            .force_z = -0.395353623308167756,
            .pitch_moment = -0.0988384058270419391,
            .yaw_moment = 0.0499167083234140774
        },
        {
            .alpha = -0.2,
            .beta = 0.1,
            .force_x = -0.259311127299319044,
            .force_y = -0.199666833293656310,
            .force_z = 0.395353623308167756,
            .pitch_moment = 0.0988384058270419391,
            .yaw_moment = 0.0499167083234140774
        },
        {
            .alpha = 0.2,
            .beta = -0.1,
            .force_x = -0.259311127299319044,
            .force_y = 0.199666833293656310,
            .force_z = -0.395353623308167756,
            .pitch_moment = -0.0988384058270419391,
            .yaw_moment = -0.0499167083234140774
        },
        {
            .alpha = -0.2,
            .beta = -0.1,
            .force_x = -0.259311127299319044,
            .force_y = 0.199666833293656310,
            .force_z = 0.395353623308167756,
            .pitch_moment = 0.0988384058270419391,
            .yaw_moment = -0.0499167083234140774
        }
    };

    const bbtc_eb_basic_aerodynamic_model_double_t model =
        ordinary_double_model();

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        const bbtc_eb_aerodynamic_angles_double_t angles =
        {
            .angle_of_attack_rad = cases[i].alpha,
            .sideslip_angle_rad = cases[i].beta
        };

        bbtc_eb_basic_aerodynamic_result_double_t result = {0};

        if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
                1.0,
                &angles,
                &model,
                &result
            ) != BBTC_STATUS_SUCCESS)
        {
            return EXIT_FAILURE;
        }

        if (!close_double(
                result.coefficients.force_x_coefficient,
                cases[i].force_x
            )
            || !close_double(
                result.coefficients.force_y_coefficient,
                cases[i].force_y
            )
            || !close_double(
                result.coefficients.force_z_coefficient,
                cases[i].force_z
            )
            || result.coefficients.roll_moment_coefficient != 0.0
            || signbit(result.coefficients.roll_moment_coefficient)
            || !close_double(
                result.coefficients.pitch_moment_coefficient,
                cases[i].pitch_moment
            )
            || !close_double(
                result.coefficients.yaw_moment_coefficient,
                cases[i].yaw_moment
            )
            || result.applicability_flags
                != BBTC_APPLICABILITY_NONE_REPORTED)
        {
            return EXIT_FAILURE;
        }
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify Mach changes applicability but never basic coefficient values.
 */
static int
test_mach_invariance_and_applicability(void)
{
    const bbtc_eb_basic_aerodynamic_model_double_t model =
        ordinary_double_model();

    const bbtc_eb_aerodynamic_angles_double_t angles =
    {
        .angle_of_attack_rad = 0.1,
        .sideslip_angle_rad = -0.05
    };

    bbtc_eb_basic_aerodynamic_result_double_t inside = {0};
    bbtc_eb_basic_aerodynamic_result_double_t outside = {0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &angles,
            &model,
            &inside
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_basic_aerodynamic_model_evaluate_double(
            5.0,
            &angles,
            &model,
            &outside
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return close_double(
               inside.coefficients.force_x_coefficient,
               outside.coefficients.force_x_coefficient
           )
            && close_double(
                inside.coefficients.force_y_coefficient,
                outside.coefficients.force_y_coefficient
            )
            && close_double(
                inside.coefficients.force_z_coefficient,
                outside.coefficients.force_z_coefficient
            )
            && close_double(
                inside.coefficients.pitch_moment_coefficient,
                outside.coefficients.pitch_moment_coefficient
            )
            && close_double(
                inside.coefficients.yaw_moment_coefficient,
                outside.coefficients.yaw_moment_coefficient
            )
            && inside.applicability_flags
                == BBTC_APPLICABILITY_NONE_REPORTED
            && outside.applicability_flags
                == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify incidence calibration is inclusive and axisymmetric.
 */
static int
test_incidence_calibration(void)
{
    const double boundary = 0.25;

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();
    model.minimum_calibrated_mach = 0.0;
    model.maximum_calibrated_mach = 10.0;
    model.maximum_calibrated_incidence_rad = boundary;

    bbtc_eb_aerodynamic_angles_double_t angles =
    {
        .angle_of_attack_rad = boundary
    };

    bbtc_eb_basic_aerodynamic_result_double_t result = {0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED)
    {
        return EXIT_FAILURE;
    }

    angles.angle_of_attack_rad = nextafter(boundary, 1.0);

    return bbtc_eb_basic_aerodynamic_model_evaluate_double(
               1.0,
               &angles,
               &model,
               &result
           ) == BBTC_STATUS_SUCCESS
            && result.applicability_flags
                == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify deterministic model validation categories and precedence.
 */
static int
test_model_validation(void)
{
    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();

    if (bbtc_eb_basic_aerodynamic_model_validate_double(NULL)
        != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    model.zero_incidence_axial_force_coefficient = INFINITY;
    model.transverse_force_slope_per_rad = NAN;

    if (bbtc_eb_basic_aerodynamic_model_validate_double(&model)
        != BBTC_STATUS_NAN_INPUT)
    {
        return EXIT_FAILURE;
    }

    model = ordinary_double_model();
    model.maximum_calibrated_mach = INFINITY;

    if (bbtc_eb_basic_aerodynamic_model_validate_double(&model)
        != BBTC_STATUS_NONFINITE_INPUT)
    {
        return EXIT_FAILURE;
    }

    model = ordinary_double_model();
    model.minimum_calibrated_mach = -1.0;

    if (bbtc_eb_basic_aerodynamic_model_validate_double(&model)
        != BBTC_STATUS_OUTSIDE_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    model = ordinary_double_model();
    model.maximum_calibrated_mach = -1.0;

    if (bbtc_eb_basic_aerodynamic_model_validate_double(&model)
        != BBTC_STATUS_OUTSIDE_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    model = ordinary_double_model();
    model.maximum_calibrated_incidence_rad =
        nextafter(fabs(atan2(0.0, -1.0)), INFINITY);

    if (bbtc_eb_basic_aerodynamic_model_validate_double(&model)
        != BBTC_STATUS_OUTSIDE_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    model = ordinary_double_model();
    model.minimum_calibrated_mach = 3.0;
    model.maximum_calibrated_mach = 2.0;

    return bbtc_eb_basic_aerodynamic_model_validate_double(&model)
            == BBTC_STATUS_INCONSISTENT_CONFIGURATION
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify evaluator diagnostic precedence and transactional failure output.
 */
static int
test_evaluator_diagnostics(void)
{
    const double pi = fabs(atan2(0.0, -1.0));
    const double half_pi = atan2(1.0, 0.0);

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();
    bbtc_eb_aerodynamic_angles_double_t angles = {0};

    bbtc_eb_basic_aerodynamic_result_double_t result =
    {
        .coefficients =
        {
            .force_x_coefficient = 9.0,
            .force_y_coefficient = 9.0,
            .force_z_coefficient = 9.0,
            .roll_moment_coefficient = 9.0,
            .pitch_moment_coefficient = 9.0,
            .yaw_moment_coefficient = 9.0
        },
        .applicability_flags = UINT64_MAX
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &angles,
            &model,
            NULL
        ) != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            NULL,
            &model,
            &result
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    /*
     * Infinity is deliberately supplied earlier in the argument set than a
     * later model NaN. The accepted global precedence requires NAN_INPUT.
     */
    angles.angle_of_attack_rad = INFINITY;
    model.transverse_moment_slope_per_rad = NAN;

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    /*
     * Mach participates in the same global NaN-before-infinity ordering.
     * A Mach NaN must dominate an angle infinity.
     */
    model = ordinary_double_model();
    angles = (bbtc_eb_aerodynamic_angles_double_t)
    {
        .angle_of_attack_rad = INFINITY
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            NAN,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    /*
     * Conversely, a model NaN must dominate an infinite Mach number even
     * though Mach is the first scalar examined by the evaluator.
     */
    model = ordinary_double_model();
    model.transverse_force_slope_per_rad = NAN;
    angles = (bbtc_eb_aerodynamic_angles_double_t){0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            INFINITY,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    /*
     * With no NaN anywhere in the numeric input set, infinite Mach is a
     * NONFINITE_INPUT diagnostic rather than an applicability extrapolation.
     */
    model = ordinary_double_model();

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            INFINITY,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_NONFINITE_INPUT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    model = ordinary_double_model();
    angles = (bbtc_eb_aerodynamic_angles_double_t){0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            -1.0,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    angles.angle_of_attack_rad = nextafter(pi, INFINITY);

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    angles = (bbtc_eb_aerodynamic_angles_double_t)
    {
        .sideslip_angle_rad = nextafter(half_pi, INFINITY)
    };

    return bbtc_eb_basic_aerodynamic_model_evaluate_double(
               1.0,
               &angles,
               &model,
               &result
           ) == BBTC_STATUS_OUTSIDE_DOMAIN
            && result_is_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify finite inputs that overflow generated coefficients fail safely.
 */
static int
test_generated_coefficient_overflow(void)
{
    const bbtc_eb_aerodynamic_angles_double_t angles =
    {
        .angle_of_attack_rad = atan2(1.0, 0.0)
    };

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();

    model.zero_incidence_axial_force_coefficient = DBL_MAX;
    model.backward_minus_forward_axial_force_coefficient = DBL_MAX;
    model.minimum_calibrated_mach = 0.0;
    model.maximum_calibrated_mach = 10.0;
    model.maximum_calibrated_incidence_rad = fabs(atan2(0.0, -1.0));

    bbtc_eb_basic_aerodynamic_result_double_t result =
    {
        .coefficients = {.force_x_coefficient = 9.0},
        .applicability_flags = UINT64_MAX
    };

    return bbtc_eb_basic_aerodynamic_model_evaluate_double(
               1.0,
               &angles,
               &model,
               &result
           ) == BBTC_STATUS_NUMERICAL_FAILURE
            && result_is_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify ordinary native-float and native-long-double execution.
 */
static int
test_other_precision_families(void)
{
    const float pi_f = fabsf(atan2f(0.0f, -1.0f));

    const bbtc_eb_basic_aerodynamic_model_float_t model_f =
    {
        .zero_incidence_axial_force_coefficient = -0.2f,
        .backward_minus_forward_axial_force_coefficient = -0.6f,
        .transverse_force_slope_per_rad = 1.5f,
        .transverse_moment_slope_per_rad = -0.25f,
        .minimum_calibrated_mach = 0.0f,
        .maximum_calibrated_mach = 5.0f,
        .maximum_calibrated_incidence_rad = pi_f
    };

    const bbtc_eb_aerodynamic_angles_float_t angles_f =
    {
        .angle_of_attack_rad = 0.2f,
        .sideslip_angle_rad = -0.1f
    };

    bbtc_eb_basic_aerodynamic_result_float_t result_f = {0};

    if (bbtc_eb_basic_aerodynamic_model_validate_float(&model_f)
            != BBTC_STATUS_SUCCESS
        || bbtc_eb_basic_aerodynamic_model_evaluate_float(
            1.0f,
            &angles_f,
            &model_f,
            &result_f
        ) != BBTC_STATUS_SUCCESS
        || !isfinite(result_f.coefficients.force_x_coefficient)
        || !isfinite(result_f.coefficients.force_y_coefficient)
        || !isfinite(result_f.coefficients.force_z_coefficient))
    {
        return EXIT_FAILURE;
    }

    const long double pi_l = fabsl(atan2l(0.0L, -1.0L));

    const bbtc_eb_basic_aerodynamic_model_long_double_t model_l =
    {
        .zero_incidence_axial_force_coefficient = -0.2L,
        .backward_minus_forward_axial_force_coefficient = -0.6L,
        .transverse_force_slope_per_rad = 1.5L,
        .transverse_moment_slope_per_rad = -0.25L,
        .minimum_calibrated_mach = 0.0L,
        .maximum_calibrated_mach = 5.0L,
        .maximum_calibrated_incidence_rad = pi_l
    };

    const bbtc_eb_aerodynamic_angles_long_double_t angles_l =
    {
        .angle_of_attack_rad = 0.2L,
        .sideslip_angle_rad = -0.1L
    };

    bbtc_eb_basic_aerodynamic_result_long_double_t result_l = {0};

    return bbtc_eb_basic_aerodynamic_model_validate_long_double(&model_l)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_basic_aerodynamic_model_evaluate_long_double(
                1.0L,
                &angles_l,
                &model_l,
                &result_l
            ) == BBTC_STATUS_SUCCESS
            && isfinite(result_l.coefficients.force_x_coefficient)
            && isfinite(result_l.coefficients.force_y_coefficient)
            && isfinite(result_l.coefficients.force_z_coefficient)
            && close_float(
                result_f.coefficients.roll_moment_coefficient,
                0.0f
            )
            && close_long_double(
                result_l.coefficients.roll_moment_coefficient,
                0.0L
            )
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}



/**
 * @brief Exercise contract-mandated endpoint and applicability cases.
 *
 * These cases are intentionally gathered separately from the ordinary
 * numerical tests because they protect semantic boundaries frozen explicitly
 * by EB3.3 section 58.21.
 */
static int
test_additional_contract_edges(void)
{
    const double pi = fabs(atan2(0.0, -1.0));

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();
    model.maximum_calibrated_incidence_rad = pi;

    bbtc_eb_basic_aerodynamic_result_double_t result = {0};

    /*
     * EB3.3 accepts both representable alpha branch endpoints. They describe
     * the same exact backward body-X direction and therefore must not acquire
     * a transverse load from native sin(-pi) roundoff.
     */
    const bbtc_eb_aerodynamic_angles_double_t negative_pi =
    {
        .angle_of_attack_rad = -pi,
        .sideslip_angle_rad = 0.0
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &negative_pi,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.coefficients.force_x_coefficient != -1.0
        || result.coefficients.force_y_coefficient != 0.0
        || result.coefficients.force_z_coefficient != 0.0
        || result.coefficients.roll_moment_coefficient != 0.0
        || result.coefficients.pitch_moment_coefficient != 0.0
        || result.coefficients.yaw_moment_coefficient != 0.0
        || signbit(result.coefficients.roll_moment_coefficient))
    {
        return EXIT_FAILURE;
    }

    /*
     * Positive transverse-moment slope is deliberately legal. It represents
     * the opposite small-incidence stability sense from the ordinary negative
     * restoring slope used by most tests.
     */
    model.transverse_moment_slope_per_rad = 0.5;

    const bbtc_eb_aerodynamic_angles_double_t positive_alpha =
    {
        .angle_of_attack_rad = 0.1,
        .sideslip_angle_rad = 0.0
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &positive_alpha,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS
        || !(result.coefficients.pitch_moment_coefficient > 0.0))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_aerodynamic_angles_double_t positive_beta =
    {
        .angle_of_attack_rad = 0.0,
        .sideslip_angle_rad = 0.1
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &positive_beta,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS
        || !(result.coefficients.yaw_moment_coefficient < 0.0))
    {
        return EXIT_FAILURE;
    }

    /*
     * Calibration escape is metadata, not execution failure. Check the lower
     * Mach boundary explicitly; the original nominal test already covers the
     * upper side.
     */
    model = ordinary_double_model();

    const bbtc_eb_aerodynamic_angles_double_t zero_angles = {0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            0.25,
            &zero_angles,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.applicability_flags
            != BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    /*
     * Simultaneous Mach and incidence violations still report one applicability
     * bit. Applicability is a bitmask of limitations, not a violation counter.
     */
    const bbtc_eb_aerodynamic_angles_double_t large_incidence =
    {
        .angle_of_attack_rad = 1.5,
        .sideslip_angle_rad = 0.0
    };

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            5.0,
            &large_incidence,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.applicability_flags
            != BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    model = ordinary_double_model();
    model.maximum_calibrated_incidence_rad = -0.1;

    if (bbtc_eb_basic_aerodynamic_model_validate_double(&model)
        != BBTC_STATUS_OUTSIDE_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    /*
     * A null model is independently required to zero nonnull caller output.
     */
    result = (bbtc_eb_basic_aerodynamic_result_double_t)
    {
        .coefficients = {.force_x_coefficient = 123.0},
        .applicability_flags = UINT64_MAX
    };

    return bbtc_eb_basic_aerodynamic_model_evaluate_double(
               1.0,
               &zero_angles,
               NULL,
               &result
           ) == BBTC_STATUS_INVALID_ARGUMENT
            && result_is_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify total-incidence classification is invariant under body-X roll.
 *
 * The two angle pairs represent directions separated from body +X by the same
 * incidence, once along +Y and once along +Z. Both must remain on the same
 * side of a calibration boundary because an axisymmetric model cannot care
 * which transverse body axis happens to contain the incidence.
 */
static int
test_axisymmetric_incidence_classification(void)
{
    const double incidence = 0.4;

    const bbtc_eb_aerodynamic_angles_double_t y_direction =
    {
        .angle_of_attack_rad = 0.0,
        .sideslip_angle_rad = incidence
    };

    const bbtc_eb_aerodynamic_angles_double_t z_direction =
    {
        .angle_of_attack_rad = incidence,
        .sideslip_angle_rad = 0.0
    };

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();
    model.minimum_calibrated_mach = 0.0;
    model.maximum_calibrated_mach = 10.0;
    model.maximum_calibrated_incidence_rad = 0.41;

    bbtc_eb_basic_aerodynamic_result_double_t y_result = {0};
    bbtc_eb_basic_aerodynamic_result_double_t z_result = {0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &y_direction,
            &model,
            &y_result
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &z_direction,
            &model,
            &z_result
        ) != BBTC_STATUS_SUCCESS
        || y_result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED
        || z_result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED)
    {
        return EXIT_FAILURE;
    }

    model.maximum_calibrated_incidence_rad = 0.39;

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &y_direction,
            &model,
            &y_result
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &z_direction,
            &model,
            &z_result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return y_result.applicability_flags
                == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
            && z_result.applicability_flags
                == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify local canonicalization never mutates caller-owned inputs.
 *
 * Negative zero is useful here because ordinary equality cannot distinguish a
 * caller's original sign bit from a locally canonicalized positive zero.
 */
static int
test_input_immutability(void)
{
    bbtc_eb_aerodynamic_angles_double_t angles =
    {
        .angle_of_attack_rad = -0.0,
        .sideslip_angle_rad = -0.0
    };

    bbtc_eb_basic_aerodynamic_model_double_t model = ordinary_double_model();
    const bbtc_eb_basic_aerodynamic_model_double_t original_model = model;

    bbtc_eb_basic_aerodynamic_result_double_t result = {0};

    if (bbtc_eb_basic_aerodynamic_model_evaluate_double(
            1.0,
            &angles,
            &model,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return signbit(angles.angle_of_attack_rad)
            && signbit(angles.sideslip_angle_rad)
            && model.zero_incidence_axial_force_coefficient
                == original_model.zero_incidence_axial_force_coefficient
            && model.backward_minus_forward_axial_force_coefficient
                == original_model.backward_minus_forward_axial_force_coefficient
            && model.transverse_force_slope_per_rad
                == original_model.transverse_force_slope_per_rad
            && model.transverse_moment_slope_per_rad
                == original_model.transverse_moment_slope_per_rad
            && model.minimum_calibrated_mach
                == original_model.minimum_calibrated_mach
            && model.maximum_calibrated_mach
                == original_model.maximum_calibrated_mach
            && model.maximum_calibrated_incidence_rad
                == original_model.maximum_calibrated_incidence_rad
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


int
main(void)
{
    if (test_forward_and_backward_axial_endpoints() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_exact_transverse_endpoints() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_axisymmetric_roll_covariance() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_fore_aft_asymmetry() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_small_incidence_cancellation_resistance() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_ordinary_signed_and_combined_coefficients() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_mach_invariance_and_applicability() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_incidence_calibration() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_model_validation() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_evaluator_diagnostics() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_generated_coefficient_overflow() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_additional_contract_edges() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_axisymmetric_incidence_classification() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_input_immutability() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_other_precision_families();
}
