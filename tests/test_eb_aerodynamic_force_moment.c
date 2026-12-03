/**
 * @file
 * @brief Contract tests for EB3.4 aerodynamic force/moment evaluation.
 *
 * These tests intentionally separate the mathematical responsibilities of
 * EB3.4:
 *
 * - coefficient dimensionalization;
 * - body-to-reference force transformation;
 * - body-frame moment preservation;
 * - orientation acceptance and local normalization;
 * - exact-zero canonicalization;
 * - deterministic diagnostic precedence;
 * - robust product representability;
 * - cancellation-aware force rotation; and
 * - native float/double/long-double operation.
 *
 * The suite uses exact binary values where practical so failures are easy to
 * interpret. Transcendental orientation cases use explicit floating-point
 * tolerances only where exact equality would be inappropriate.
 */

#include <bbtc/external_ballistics/aerodynamic_force_moment.h>

#include <float.h>
#include <math.h>
#include <stdlib.h>


/**
 * @brief Relative/absolute comparison for native-double geometric checks.
 */
static int
close_double(const double actual,
             const double expected)
{
    const double scale = fmax(1.0, fabs(expected));
    const double tolerance = 1024.0 * DBL_EPSILON * scale;

    return fabs(actual - expected) <= tolerance;
}


/**
 * @brief Require the complete native-double B8 result to be positive zero.
 */
static int
result_is_positive_zero_double(
    const bbtc_eb_force_moment_double_t* const result
)
{
    const double values[] =
    {
        result->applied_force_reference_n.x,
        result->applied_force_reference_n.y,
        result->applied_force_reference_n.z,
        result->applied_moment_body_n_m.x,
        result->applied_moment_body_n_m.y,
        result->applied_moment_body_n_m.z
    };

    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    {
        if (values[i] != 0.0 || signbit(values[i]))
            return 0;
    }

    return 1;
}


/**
 * @brief Construct a nonzero destination used to prove transactional clearing.
 */
static bbtc_eb_force_moment_double_t
nonzero_result_double(void)
{
    return (bbtc_eb_force_moment_double_t)
    {
        .applied_force_reference_n = {1.0, -2.0, 3.0},
        .applied_moment_body_n_m = {-4.0, 5.0, -6.0}
    };
}


/**
 * @brief Verify exact identity-orientation dimensionalization.
 *
 * q=2, S=3, and d=4 give force scale 6 and moment scale 24.
 */
static int
test_identity_dimensionalization(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .force_y_coefficient = -2.0,
        .force_z_coefficient = 0.5,
        .roll_moment_coefficient = 0.25,
        .pitch_moment_coefficient = -0.5,
        .yaw_moment_coefficient = 1.0
    };

    bbtc_eb_force_moment_double_t result = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            2.0,
            3.0,
            4.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result.applied_force_reference_n.x == 6.0
            && result.applied_force_reference_n.y == -12.0
            && result.applied_force_reference_n.z == 3.0
            && result.applied_moment_body_n_m.x == 6.0
            && result.applied_moment_body_n_m.y == -12.0
            && result.applied_moment_body_n_m.z == 24.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify that S_ref scales force and moment while d_ref scales only moment.
 */
static int
test_reference_geometry_independence(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};
    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .force_y_coefficient = -1.0,
        .roll_moment_coefficient = 1.0,
        .pitch_moment_coefficient = -1.0
    };

    bbtc_eb_force_moment_double_t base = {0};
    bbtc_eb_force_moment_double_t doubled_area = {0};
    bbtc_eb_force_moment_double_t doubled_diameter = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            2.0, 3.0, 4.0, &orientation, &coefficients, &base
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_aerodynamic_force_moment_evaluate_double(
            2.0, 6.0, 4.0, &orientation, &coefficients, &doubled_area
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_aerodynamic_force_moment_evaluate_double(
            2.0, 3.0, 8.0, &orientation, &coefficients, &doubled_diameter
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (doubled_area.applied_force_reference_n.x
            != 2.0 * base.applied_force_reference_n.x
        || doubled_area.applied_force_reference_n.y
            != 2.0 * base.applied_force_reference_n.y
        || doubled_area.applied_moment_body_n_m.x
            != 2.0 * base.applied_moment_body_n_m.x
        || doubled_area.applied_moment_body_n_m.y
            != 2.0 * base.applied_moment_body_n_m.y)
    {
        return EXIT_FAILURE;
    }

    if (doubled_diameter.applied_force_reference_n.x
            != base.applied_force_reference_n.x
        || doubled_diameter.applied_force_reference_n.y
            != base.applied_force_reference_n.y
        || doubled_diameter.applied_moment_body_n_m.x
            != 2.0 * base.applied_moment_body_n_m.x
        || doubled_diameter.applied_moment_body_n_m.y
            != 2.0 * base.applied_moment_body_n_m.y)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify an exact 180-degree body-to-reference rotation about body +X.
 */
static int
test_exact_half_turn_rotation(void)
{
    const bbtc_eb_quat_double_t orientation =
    {
        .x = 1.0,
        .w = 0.0
    };

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .force_y_coefficient = -2.0,
        .force_z_coefficient = 0.5,
        .roll_moment_coefficient = 0.25,
        .pitch_moment_coefficient = -0.5,
        .yaw_moment_coefficient = 1.0
    };

    bbtc_eb_force_moment_double_t result = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            2.0, 3.0, 4.0, &orientation, &coefficients, &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    /*
     * +X is unchanged by the rotation; body +Y and +Z reverse in reference
     * axes. The moment is deliberately not rotated at all.
     */
    return result.applied_force_reference_n.x == 6.0
            && result.applied_force_reference_n.y == 12.0
            && result.applied_force_reference_n.z == -3.0
            && result.applied_moment_body_n_m.x == 6.0
            && result.applied_moment_body_n_m.y == -12.0
            && result.applied_moment_body_n_m.z == 24.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify a 90-degree body-to-reference rotation about +Z.
 */
static int
test_quarter_turn_rotation(void)
{
    const double half_angle_component = sqrt(0.5);

    const bbtc_eb_quat_double_t orientation =
    {
        .z = half_angle_component,
        .w = half_angle_component
    };

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0
    };

    bbtc_eb_force_moment_double_t result = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, &orientation, &coefficients, &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return close_double(result.applied_force_reference_n.x, 0.0)
            && close_double(result.applied_force_reference_n.y, 1.0)
            && close_double(result.applied_force_reference_n.z, 0.0)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify a non-axis-aligned exact-unit quaternion.
 *
 * q=(1/2,1/2,1/2,1/2) maps a body vector (x,y,z) to reference (z,x,y).
 */
static int
test_general_orientation(void)
{
    const bbtc_eb_quat_double_t orientation =
    {
        .x = 0.5,
        .y = 0.5,
        .z = 0.5,
        .w = 0.5
    };

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .force_y_coefficient = 2.0,
        .force_z_coefficient = 3.0,
        .roll_moment_coefficient = 4.0,
        .pitch_moment_coefficient = 5.0,
        .yaw_moment_coefficient = 6.0
    };

    bbtc_eb_force_moment_double_t result = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, &orientation, &coefficients, &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result.applied_force_reference_n.x == 3.0
            && result.applied_force_reference_n.y == 1.0
            && result.applied_force_reference_n.z == 2.0
            && result.applied_moment_body_n_m.x == 4.0
            && result.applied_moment_body_n_m.y == 5.0
            && result.applied_moment_body_n_m.z == 6.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify quaternion sign equivalence and force-magnitude invariance.
 */
static int
test_quaternion_sign_equivalence(void)
{
    const bbtc_eb_quat_double_t positive =
    {
        .x = 0.5,
        .y = 0.5,
        .z = 0.5,
        .w = 0.5
    };

    const bbtc_eb_quat_double_t negative =
    {
        .x = -0.5,
        .y = -0.5,
        .z = -0.5,
        .w = -0.5
    };

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .force_y_coefficient = 2.0,
        .force_z_coefficient = 3.0
    };

    bbtc_eb_force_moment_double_t first = {0};
    bbtc_eb_force_moment_double_t second = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, &positive, &coefficients, &first
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, &negative, &coefficients, &second
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (first.applied_force_reference_n.x
            != second.applied_force_reference_n.x
        || first.applied_force_reference_n.y
            != second.applied_force_reference_n.y
        || first.applied_force_reference_n.z
            != second.applied_force_reference_n.z)
    {
        return EXIT_FAILURE;
    }

    const double body_norm_squared = 1.0 + 4.0 + 9.0;
    const double reference_norm_squared =
        first.applied_force_reference_n.x
            * first.applied_force_reference_n.x
        + first.applied_force_reference_n.y
            * first.applied_force_reference_n.y
        + first.applied_force_reference_n.z
            * first.applied_force_reference_n.z;

    return reference_norm_squared == body_norm_squared
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify accepted near-unit orientation normalization.
 */
static int
test_near_unit_orientation_normalization(void)
{
    const bbtc_eb_quat_double_t orientation =
    {
        .w = nextafter(1.0, 2.0)
    };

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .force_y_coefficient = -2.0,
        .force_z_coefficient = 3.0
    };

    bbtc_eb_force_moment_double_t result = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, &orientation, &coefficients, &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return close_double(result.applied_force_reference_n.x, 1.0)
            && close_double(result.applied_force_reference_n.y, -2.0)
            && close_double(result.applied_force_reference_n.z, 3.0)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify the mandatory zero-dynamic-pressure fast path.
 */
static int
test_zero_dynamic_pressure(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = DBL_MAX,
        .force_y_coefficient = -DBL_MAX,
        .force_z_coefficient = DBL_MAX,
        .roll_moment_coefficient = -DBL_MAX,
        .pitch_moment_coefficient = DBL_MAX,
        .yaw_moment_coefficient = -DBL_MAX
    };

    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            -0.0,
            DBL_MAX,
            DBL_MAX,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result_is_positive_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify zero pressure does not bypass earlier validation.
 */
static int
test_zero_pressure_validation_precedence(void)
{
    bbtc_eb_quat_double_t orientation = {.w = 1.0};
    bbtc_eb_aerodynamic_coefficients_double_t coefficients = {0};
    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    coefficients.force_x_coefficient = NAN;

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            0.0,
            INFINITY,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    coefficients = (bbtc_eb_aerodynamic_coefficients_double_t){0};
    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            0.0,
            INFINITY,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NONFINITE_INPUT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            0.0,
            0.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    orientation = (bbtc_eb_quat_double_t){.w = 2.0};
    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            0.0,
            1.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify null pointers and scalar domain failures are transactional.
 */
static int
test_pointer_and_domain_failures(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};
    const bbtc_eb_aerodynamic_coefficients_double_t coefficients = {0};
    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, &orientation, &coefficients, NULL
        ) != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, NULL, &coefficients, &result
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, &orientation, NULL, &result
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            -1.0, 1.0, 1.0, &orientation, &coefficients, &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, -1.0, 1.0, &orientation, &coefficients, &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 0.0, &orientation, &coefficients, &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify global NaN precedence and ordinary infinity classification.
 */
static int
test_nonfinite_precedence(void)
{
    bbtc_eb_quat_double_t orientation = {.w = 1.0};
    bbtc_eb_aerodynamic_coefficients_double_t coefficients = {0};
    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    coefficients.pitch_moment_coefficient = NAN;
    orientation.x = INFINITY;

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            INFINITY,
            1.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    orientation = (bbtc_eb_quat_double_t){.w = 1.0};
    coefficients = (bbtc_eb_aerodynamic_coefficients_double_t){0};
    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            INFINITY,
            1.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NONFINITE_INPUT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify signed-zero coefficient outputs are canonicalized to +0.
 */
static int
test_signed_zero_canonicalization(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = -0.0,
        .force_y_coefficient = -0.0,
        .force_z_coefficient = -0.0,
        .roll_moment_coefficient = -0.0,
        .pitch_moment_coefficient = -0.0,
        .yaw_moment_coefficient = -0.0
    };

    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0, 1.0, 1.0, &orientation, &coefficients, &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result_is_positive_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Prove robust product evaluation survives avoidable overflow.
 */
static int
test_robust_product_representability(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        /*
         * A naive shared q*S evaluates DBL_MAX*2 and overflows. The actual
         * force component is DBL_MAX*2*0.25 = DBL_MAX/2.
         */
        .force_x_coefficient = 0.25,

        /*
         * Moment:
         * DBL_MAX * 2 * 0.5 * 0.25 = DBL_MAX/4.
         */
        .pitch_moment_coefficient = 0.25
    };

    bbtc_eb_force_moment_double_t result = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            DBL_MAX,
            2.0,
            0.5,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return close_double(
               result.applied_force_reference_n.x,
               DBL_MAX * 0.5
           )
            && close_double(
                result.applied_moment_body_n_m.y,
                DBL_MAX * 0.25
            )
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify unrepresentable force and moment components fail transactionally.
 */
static int
test_generated_overflow(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};
    bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0
    };

    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            DBL_MAX,
            2.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NUMERICAL_FAILURE
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    coefficients = (bbtc_eb_aerodynamic_coefficients_double_t)
    {
        .roll_moment_coefficient = 1.0
    };
    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            DBL_MAX,
            1.0,
            2.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NUMERICAL_FAILURE
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify unavoidable final underflow is successful exact zero.
 */
static int
test_final_underflow(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .roll_moment_coefficient = 1.0
    };

    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            DBL_MIN,
            DBL_MIN,
            DBL_MIN,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result_is_positive_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Exercise cancellation-aware rotation with near-maximum body loads.
 *
 * The chosen quaternion has a first rotation-matrix row approximately
 * (1/sqrt(3), 1/sqrt(3), 1/sqrt(3)). With body-X and body-Y forces both
 * 0.9*DBL_MAX, adding those two same-sign first-row contributions first would
 * overflow. The negative body-Z contribution makes the final reference-X
 * result representable, so EB3.4 must preferentially exploit cancellation.
 *
 * The remaining reference components are also finite for this particular
 * vector, making the complete rotated force a valid output.
 */
static int
test_rotation_cancellation(void)
{
    const bbtc_eb_quat_double_t orientation =
    {
        .x = 0.8804762392171482,
        .y = 0.36470519963100057,
        .z = 0.27984814233312066,
        .w = 0.11591689595929527
    };

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 0.9 * DBL_MAX,
        .force_y_coefficient = 0.9 * DBL_MAX,
        .force_z_coefficient = -0.3 * DBL_MAX
    };

    bbtc_eb_force_moment_double_t result = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0,
            1.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return isfinite(result.applied_force_reference_n.x)
            && isfinite(result.applied_force_reference_n.y)
            && isfinite(result.applied_force_reference_n.z)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Complete scalar-domain boundary coverage.
 *
 * These cases make the accepted zero/negative geometry requirements explicit
 * rather than relying on neighboring tests to imply them. They also verify
 * that the zero-pressure fast path cannot bypass reference-geometry or
 * orientation-domain validation.
 */
static int
test_additional_domain_boundaries(void)
{
    const bbtc_eb_quat_double_t valid_orientation = {.w = 1.0};
    const bbtc_eb_quat_double_t invalid_orientation = {.w = 2.0};
    const bbtc_eb_aerodynamic_coefficients_double_t coefficients = {0};
    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0,
            0.0,
            1.0,
            &valid_orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0,
            1.0,
            -1.0,
            &valid_orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            0.0,
            -1.0,
            1.0,
            &valid_orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            0.0,
            1.0,
            0.0,
            &valid_orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            0.0,
            1.0,
            -1.0,
            &valid_orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0,
            1.0,
            1.0,
            &invalid_orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Exercise global NaN precedence across distinct input categories.
 *
 * The evaluator performs one complete NaN pass before considering infinity.
 * These collisions prove that an infinity in an earlier input category cannot
 * mask a NaN elsewhere in the complete EB3.4 numeric input set.
 */
static int
test_additional_nan_precedence(void)
{
    bbtc_eb_quat_double_t orientation = {.w = 1.0};
    bbtc_eb_aerodynamic_coefficients_double_t coefficients = {0};
    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    coefficients.force_x_coefficient = INFINITY;

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            NAN,
            1.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    orientation = (bbtc_eb_quat_double_t)
    {
        .x = NAN,
        .w = 1.0
    };
    coefficients = (bbtc_eb_aerodynamic_coefficients_double_t){0};
    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            INFINITY,
            1.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    orientation = (bbtc_eb_quat_double_t)
    {
        .x = INFINITY,
        .w = 1.0
    };
    coefficients = (bbtc_eb_aerodynamic_coefficients_double_t)
    {
        .force_z_coefficient = NAN
    };
    result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0,
            INFINITY,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_positive_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Prove exact-zero coefficients do not require an overflowing scale.
 *
 * All scalar inputs are finite, but naive q*S and q*S*d products would
 * overflow. Because every aerodynamic coefficient is exactly zero, every
 * physical body-load component is nevertheless exactly zero.
 */
static int
test_zero_coefficients_with_extreme_scales(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};
    const bbtc_eb_aerodynamic_coefficients_double_t coefficients = {0};
    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            DBL_MAX,
            DBL_MAX,
            DBL_MAX,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result_is_positive_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify a finite subnormal body load remains successful.
 *
 * On implementations supporting IEEE-style double subnormals, DBL_MIN/2 is
 * finite and representable. EB3.4 must preserve it rather than confusing a
 * subnormal result with numerical failure or unavoidable underflow-to-zero.
 */
static int
test_finite_subnormal_result(void)
{
#if defined(DBL_HAS_SUBNORM) && DBL_HAS_SUBNORM == 1
    const double expected = DBL_MIN * 0.5;

    if (expected == 0.0 || expected >= DBL_MIN)
        return EXIT_FAILURE;

    const bbtc_eb_quat_double_t orientation = {.w = 1.0};

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .roll_moment_coefficient = 1.0
    };

    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            DBL_MIN,
            0.5,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (result.applied_force_reference_n.x != expected
        || result.applied_moment_body_n_m.x != expected)
    {
        return EXIT_FAILURE;
    }

    if (!isfinite(result.applied_force_reference_n.x)
        || !isfinite(result.applied_moment_body_n_m.x))
    {
        return EXIT_FAILURE;
    }
#endif

    return EXIT_SUCCESS;
}


/**
 * @brief Freeze body-load representability before coordinate rotation.
 *
 * The mathematical body-X force is 1.5*DBL_MAX and therefore cannot be
 * represented by native double. The orientation distributes body +X among
 * multiple reference axes, whose hypothetical individual coordinates could be
 * representable.
 *
 * The accepted contract intentionally judges body-load representability before
 * force rotation, so coordinate transformation must not "rescue" an
 * unrepresentable body component.
 */
static int
test_body_representability_precedes_rotation(void)
{
    const bbtc_eb_quat_double_t orientation =
    {
        .x = 0.0,
        .y = -0.32505758367186816,
        .z = 0.32505758367186816,
        .w = 0.8880738339771151
    };

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0
    };

    bbtc_eb_force_moment_double_t result = nonzero_result_double();

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            DBL_MAX,
            1.5,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_NUMERICAL_FAILURE)
    {
        return EXIT_FAILURE;
    }

    return result_is_positive_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Exercise robust products in float and long-double families.
 *
 * Each case deliberately makes a naive shared q*S product overflow while the
 * complete coefficient-scaled force and moment remain representable.
 *
 * The long-double case also guards against accidentally routing that evaluator
 * through native double.
 */
static int
test_other_precision_robust_products(void)
{
    const bbtc_eb_quat_float_t orientation_float = {.w = 1.0f};

    const bbtc_eb_aerodynamic_coefficients_float_t coefficients_float =
    {
        .force_x_coefficient = 0.25f,
        .pitch_moment_coefficient = 0.25f
    };

    bbtc_eb_force_moment_float_t result_float = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_float(
            FLT_MAX,
            2.0f,
            0.5f,
            &orientation_float,
            &coefficients_float,
            &result_float
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (result_float.applied_force_reference_n.x != FLT_MAX * 0.5f
        || result_float.applied_moment_body_n_m.y != FLT_MAX * 0.25f)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_long_double_t orientation_long_double =
    {
        .w = 1.0L
    };

    const bbtc_eb_aerodynamic_coefficients_long_double_t
        coefficients_long_double =
    {
        .force_x_coefficient = 0.25L,
        .pitch_moment_coefficient = 0.25L
    };

    bbtc_eb_force_moment_long_double_t result_long_double = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_long_double(
            LDBL_MAX,
            2.0L,
            0.5L,
            &orientation_long_double,
            &coefficients_long_double,
            &result_long_double
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (result_long_double.applied_force_reference_n.x
            != LDBL_MAX * 0.5L
        || result_long_double.applied_moment_body_n_m.y
            != LDBL_MAX * 0.25L)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verify caller-owned orientation and coefficient records are immutable.
 */
static int
test_input_immutability(void)
{
    const bbtc_eb_quat_double_t orientation =
    {
        .x = 0.5,
        .y = 0.5,
        .z = 0.5,
        .w = 0.5
    };

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = -1.0,
        .force_y_coefficient = 2.0,
        .force_z_coefficient = -3.0,
        .roll_moment_coefficient = 4.0,
        .pitch_moment_coefficient = -5.0,
        .yaw_moment_coefficient = 6.0
    };

    const bbtc_eb_quat_double_t original_orientation = orientation;
    const bbtc_eb_aerodynamic_coefficients_double_t original_coefficients =
        coefficients;

    bbtc_eb_force_moment_double_t result = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_double(
            1.0,
            1.0,
            1.0,
            &orientation,
            &coefficients,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (orientation.x != original_orientation.x
        || orientation.y != original_orientation.y
        || orientation.z != original_orientation.z
        || orientation.w != original_orientation.w)
    {
        return EXIT_FAILURE;
    }

    if (coefficients.force_x_coefficient
            != original_coefficients.force_x_coefficient
        || coefficients.force_y_coefficient
            != original_coefficients.force_y_coefficient
        || coefficients.force_z_coefficient
            != original_coefficients.force_z_coefficient
        || coefficients.roll_moment_coefficient
            != original_coefficients.roll_moment_coefficient
        || coefficients.pitch_moment_coefficient
            != original_coefficients.pitch_moment_coefficient
        || coefficients.yaw_moment_coefficient
            != original_coefficients.yaw_moment_coefficient)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Exercise the native-float and native-long-double public families.
 */
static int
test_other_precision_families(void)
{
    const bbtc_eb_quat_float_t orientation_float = {.w = 1.0f};
    const bbtc_eb_aerodynamic_coefficients_float_t coefficients_float =
    {
        .force_x_coefficient = 1.0f,
        .force_y_coefficient = -2.0f,
        .roll_moment_coefficient = 0.5f
    };
    bbtc_eb_force_moment_float_t result_float = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_float(
            2.0f,
            3.0f,
            4.0f,
            &orientation_float,
            &coefficients_float,
            &result_float
        ) != BBTC_STATUS_SUCCESS
        || result_float.applied_force_reference_n.x != 6.0f
        || result_float.applied_force_reference_n.y != -12.0f
        || result_float.applied_moment_body_n_m.x != 12.0f)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_long_double_t orientation_long_double = {.w = 1.0L};
    const bbtc_eb_aerodynamic_coefficients_long_double_t
        coefficients_long_double =
    {
        .force_x_coefficient = 1.0L,
        .force_z_coefficient = -2.0L,
        .yaw_moment_coefficient = 0.5L
    };
    bbtc_eb_force_moment_long_double_t result_long_double = {0};

    if (bbtc_eb_aerodynamic_force_moment_evaluate_long_double(
            2.0L,
            3.0L,
            4.0L,
            &orientation_long_double,
            &coefficients_long_double,
            &result_long_double
        ) != BBTC_STATUS_SUCCESS
        || result_long_double.applied_force_reference_n.x != 6.0L
        || result_long_double.applied_force_reference_n.z != -12.0L
        || result_long_double.applied_moment_body_n_m.z != 12.0L)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


int
main(void)
{
    if (test_identity_dimensionalization() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_reference_geometry_independence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_exact_half_turn_rotation() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_quarter_turn_rotation() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_general_orientation() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_quaternion_sign_equivalence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_near_unit_orientation_normalization() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_zero_dynamic_pressure() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_zero_pressure_validation_precedence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_pointer_and_domain_failures() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_nonfinite_precedence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_signed_zero_canonicalization() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_robust_product_representability() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_generated_overflow() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_final_underflow() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_rotation_cancellation() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_additional_domain_boundaries() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_additional_nan_precedence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_zero_coefficients_with_extreme_scales() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_finite_subnormal_result() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_body_representability_precedes_rotation() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_other_precision_robust_products() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_input_immutability() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_other_precision_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
