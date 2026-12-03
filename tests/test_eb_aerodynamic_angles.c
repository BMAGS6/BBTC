/**
 * @file
 * @brief Tests the EB3.2 aerodynamic-angle kinematics contract.
 *
 * The suite intentionally attacks both ordinary aerodynamic directions and the
 * numerical edge cases that motivated the frozen EB3.2 scaled-ratio design.
 *
 * Coverage includes:
 *
 * - all three frozen public evaluator signatures;
 * - exact forward-axis behavior and signed-zero canonicalization;
 * - positive and negative angle of attack;
 * - positive and negative sideslip;
 * - combined nonzero alpha/beta cases;
 * - exact negative-X branch canonicalization;
 * - non-axis-aligned behavior on both sides of the negative-X branch cut;
 * - positive-scale invariance;
 * - X-Z projections whose mathematical unscaled magnitude exceeds MAX;
 * - extremely lateral finite vectors spanning enormous dynamic range;
 * - minimal/subnormal but still directionally defined vectors;
 * - zero and pure-lateral domain rejection;
 * - NaN-before-infinity diagnostic precedence;
 * - transactional exact-zero failure output; and
 * - native float, double, and long-double execution.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stdlib.h>


typedef bbtc_status_e
(*aerodynamic_angles_float_fn)(
    const bbtc_eb_vec3_float_t*,
    bbtc_eb_aerodynamic_angles_float_t*
);

typedef bbtc_status_e
(*aerodynamic_angles_double_fn)(
    const bbtc_eb_vec3_double_t*,
    bbtc_eb_aerodynamic_angles_double_t*
);

typedef bbtc_status_e
(*aerodynamic_angles_long_double_fn)(
    const bbtc_eb_vec3_long_double_t*,
    bbtc_eb_aerodynamic_angles_long_double_t*
);


static_assert(
    _Generic(
        &bbtc_eb_aerodynamic_angles_evaluate_float,
        aerodynamic_angles_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_aerodynamic_angles_evaluate_double,
        aerodynamic_angles_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_aerodynamic_angles_evaluate_long_double,
        aerodynamic_angles_long_double_fn: 1,
        default: 0
    )
);


/** @brief EB3.2 frozen non-exact comparison policy for native float. */
static int
close_float(float actual, float expected)
{
    const float scale = fmaxf(1.0f, fabsf(expected));

    return fabsf(actual - expected)
        <= 256.0f * FLT_EPSILON * scale;
}


/** @brief EB3.2 frozen non-exact comparison policy for native double. */
static int
close_double(double actual, double expected)
{
    const double scale = fmax(1.0, fabs(expected));

    return fabs(actual - expected)
        <= 256.0 * DBL_EPSILON * scale;
}


/** @brief EB3.2 frozen non-exact comparison policy for native long double. */
static int
close_long_double(long double actual, long double expected)
{
    const long double scale = fmaxl(1.0L, fabsl(expected));

    return fabsl(actual - expected)
        <= 256.0L * LDBL_EPSILON * scale;
}


/** @brief Report whether a native-double EB3.2 result is exact all-zero. */
static int
angles_are_zero_double(const bbtc_eb_aerodynamic_angles_double_t* const value)
{
    return value->angle_of_attack_rad == 0.0
        && value->sideslip_angle_rad == 0.0;
}


/**
 * @brief Verify exact forward flight, signed-zero canonicalization, and input
 *        immutability.
 */
static int
test_forward_axis_and_signed_zero(void)
{
    bbtc_eb_vec3_double_t input =
    {
        .x = 1.0,
        .y = -0.0,
        .z = -0.0
    };

    const bbtc_eb_vec3_double_t before = input;

    bbtc_eb_aerodynamic_angles_double_t result =
    {
        .angle_of_attack_rad = 9.0,
        .sideslip_angle_rad = 9.0
    };

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (result.angle_of_attack_rad != 0.0
        || result.sideslip_angle_rad != 0.0
        || signbit(result.angle_of_attack_rad)
        || signbit(result.sideslip_angle_rad))
    {
        return EXIT_FAILURE;
    }

    return input.x == before.x
            && input.y == before.y
            && input.z == before.z
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify positive/negative alpha and beta plus a combined 3-D direction.
 */
static int
test_ordinary_angle_directions(void)
{
    bbtc_eb_aerodynamic_angles_double_t result = {0};
    bbtc_eb_vec3_double_t input = {.x = 1.0, .z = 1.0};

    /*
     * These expected values are independent mathematical reference constants,
     * not values produced by the same atan2/hypot path under test.
     *
     * pi / 4:
     *
     *     0.785398163397448309615660845819875721...
     *
     * atan2(1, sqrt(2)) == asin(1 / sqrt(3)):
     *
     *     0.615479708670387341067464589123993688...
     *
     * Supplying the expected values independently prevents a defect in the
     * production transcendental-expression wiring from being mirrored by the
     * test oracle.
     */
    const double quarter_pi =
        0.785398163397448309615660845819875721;
    const double combined_beta =
        0.615479708670387341067464589123993688;

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_SUCCESS
        || !close_double(result.angle_of_attack_rad, quarter_pi)
        || result.sideslip_angle_rad != 0.0)
    {
        return EXIT_FAILURE;
    }

    input = (bbtc_eb_vec3_double_t){.x = 1.0, .z = -1.0};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_SUCCESS
        || !close_double(result.angle_of_attack_rad, -quarter_pi)
        || result.sideslip_angle_rad != 0.0)
    {
        return EXIT_FAILURE;
    }

    input = (bbtc_eb_vec3_double_t){.x = 1.0, .y = 1.0};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_SUCCESS
        || result.angle_of_attack_rad != 0.0
        || !close_double(result.sideslip_angle_rad, quarter_pi))
    {
        return EXIT_FAILURE;
    }

    input = (bbtc_eb_vec3_double_t){.x = 1.0, .y = -1.0};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_SUCCESS
        || result.angle_of_attack_rad != 0.0
        || !close_double(result.sideslip_angle_rad, -quarter_pi))
    {
        return EXIT_FAILURE;
    }

    input = (bbtc_eb_vec3_double_t)
    {
        .x = 1.0,
        .y = 1.0,
        .z = 1.0
    };

    return bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
               == BBTC_STATUS_SUCCESS
            && close_double(result.angle_of_attack_rad, quarter_pi)
            && close_double(result.sideslip_angle_rad, combined_beta)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify exact negative-X canonicalization and ordinary branch-cut
 *        behavior immediately above and below that axis.
 */
static int
test_backward_axis_and_branch_cut(void)
{
    const double pi = fabs(atan2(0.0, -1.0));

    bbtc_eb_vec3_double_t input =
    {
        .x = -1.0,
        .y = -0.0,
        .z = -0.0
    };

    bbtc_eb_aerodynamic_angles_double_t result = {0};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_SUCCESS
        || result.angle_of_attack_rad != pi
        || result.sideslip_angle_rad != 0.0
        || signbit(result.sideslip_angle_rad))
    {
        return EXIT_FAILURE;
    }

    /*
     * The branch rule belongs to the X-Z projection, not only to a completely
     * axial three-dimensional vector. A nonzero +Y component therefore leaves
     * alpha at the canonical +pi endpoint while producing positive sideslip.
     */
    input = (bbtc_eb_vec3_double_t)
    {
        .x = -1.0,
        .y = 1.0,
        .z = 0.0
    };

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_SUCCESS
        || result.angle_of_attack_rad != pi
        || result.sideslip_angle_rad <= 0.0
        || !isfinite(result.sideslip_angle_rad))
    {
        return EXIT_FAILURE;
    }

    const double tiny = nextafter(0.0, 1.0);

    input = (bbtc_eb_vec3_double_t){.x = -1.0, .z = tiny};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_SUCCESS
        || result.angle_of_attack_rad != atan2(tiny, -1.0)
        || !isfinite(result.angle_of_attack_rad))
    {
        return EXIT_FAILURE;
    }

    input = (bbtc_eb_vec3_double_t){.x = -1.0, .z = -tiny};

    return bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
               == BBTC_STATUS_SUCCESS
            && result.angle_of_attack_rad == atan2(-tiny, -1.0)
            && isfinite(result.angle_of_attack_rad)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify direction-only behavior under a positive representable scale.
 */
static int
test_positive_scale_invariance(void)
{
    const bbtc_eb_vec3_double_t first_input =
    {
        .x = 3.0,
        .y = -4.0,
        .z = 12.0
    };

    const bbtc_eb_vec3_double_t second_input =
    {
        .x = 48.0,
        .y = -64.0,
        .z = 192.0
    };

    bbtc_eb_aerodynamic_angles_double_t first = {0};
    bbtc_eb_aerodynamic_angles_double_t second = {0};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(
            &first_input,
            &first
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_aerodynamic_angles_evaluate_double(
            &second_input,
            &second
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return close_double(
               first.angle_of_attack_rad,
               second.angle_of_attack_rad
           )
            && close_double(
                first.sideslip_angle_rad,
                second.sideslip_angle_rad
            )
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify MAX-scale X-Z projections succeed in every native family.
 *
 * For `(MAX, MAX, MAX)`, the mathematical unscaled X-Z projection is
 * `sqrt(2) * MAX`, which is not representable. The final angles are perfectly
 * representable, so EB3.2 must succeed without ever requiring that projection
 * magnitude to exist as a scalar value.
 */
static int
test_unscaled_projection_overflow_all_families(void)
{
    const bbtc_eb_vec3_float_t vf =
    {
        .x = FLT_MAX,
        .y = FLT_MAX,
        .z = FLT_MAX
    };
    bbtc_eb_aerodynamic_angles_float_t rf = {0};

    const float expected_alpha_f = atan2f(1.0f, 1.0f);
    const float expected_beta_f = atan2f(1.0f, hypotf(1.0f, 1.0f));

    if (bbtc_eb_aerodynamic_angles_evaluate_float(&vf, &rf)
            != BBTC_STATUS_SUCCESS
        || !close_float(rf.angle_of_attack_rad, expected_alpha_f)
        || !close_float(rf.sideslip_angle_rad, expected_beta_f))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_double_t vd =
    {
        .x = DBL_MAX,
        .y = DBL_MAX,
        .z = DBL_MAX
    };
    bbtc_eb_aerodynamic_angles_double_t rd = {0};

    const double expected_alpha_d = atan2(1.0, 1.0);
    const double expected_beta_d = atan2(1.0, hypot(1.0, 1.0));

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&vd, &rd)
            != BBTC_STATUS_SUCCESS
        || !close_double(rd.angle_of_attack_rad, expected_alpha_d)
        || !close_double(rd.sideslip_angle_rad, expected_beta_d))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_long_double_t vl =
    {
        .x = LDBL_MAX,
        .y = LDBL_MAX,
        .z = LDBL_MAX
    };
    bbtc_eb_aerodynamic_angles_long_double_t rl = {0};

    const long double expected_alpha_l = atan2l(1.0L, 1.0L);
    const long double expected_beta_l =
        atan2l(1.0L, hypotl(1.0L, 1.0L));

    return bbtc_eb_aerodynamic_angles_evaluate_long_double(&vl, &rl)
               == BBTC_STATUS_SUCCESS
            && close_long_double(rl.angle_of_attack_rad, expected_alpha_l)
            && close_long_double(rl.sideslip_angle_rad, expected_beta_l)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify enormous lateral dynamic range remains nondegenerate.
 *
 * Each X component is the smallest positive representable value while Y is the
 * family's maximum finite value. The common-scale projection ratio is allowed
 * to underflow to zero; the original X-Z projection is nevertheless nonzero,
 * so the operation must succeed and may round beta to exactly +pi/2.
 */
static int
test_extremely_lateral_all_families(void)
{
    const bbtc_eb_vec3_float_t vf =
    {
        .x = nextafterf(0.0f, 1.0f),
        .y = FLT_MAX
    };
    bbtc_eb_aerodynamic_angles_float_t rf = {0};

    if (bbtc_eb_aerodynamic_angles_evaluate_float(&vf, &rf)
            != BBTC_STATUS_SUCCESS
        || rf.angle_of_attack_rad != 0.0f
        || rf.sideslip_angle_rad != atan2f(1.0f, 0.0f))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_double_t vd =
    {
        .x = nextafter(0.0, 1.0),
        .y = DBL_MAX
    };
    bbtc_eb_aerodynamic_angles_double_t rd = {0};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&vd, &rd)
            != BBTC_STATUS_SUCCESS
        || rd.angle_of_attack_rad != 0.0
        || rd.sideslip_angle_rad != atan2(1.0, 0.0))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_long_double_t vl =
    {
        .x = nextafterl(0.0L, 1.0L),
        .y = LDBL_MAX
    };
    bbtc_eb_aerodynamic_angles_long_double_t rl = {0};

    return bbtc_eb_aerodynamic_angles_evaluate_long_double(&vl, &rl)
               == BBTC_STATUS_SUCCESS
            && rl.angle_of_attack_rad == 0.0L
            && rl.sideslip_angle_rad == atan2l(1.0L, 0.0L)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify minimal/subnormal vectors remain directionally meaningful.
 *
 * Scaling all three components down to the smallest positive representable
 * value must not turn a nonzero direction into the zero-vector degeneracy.
 */
static int
test_minimal_nonzero_all_families(void)
{
    const float sf = nextafterf(0.0f, 1.0f);
    const bbtc_eb_vec3_float_t vf = {.x = sf, .y = sf, .z = sf};
    bbtc_eb_aerodynamic_angles_float_t rf = {0};

    if (bbtc_eb_aerodynamic_angles_evaluate_float(&vf, &rf)
            != BBTC_STATUS_SUCCESS
        || !close_float(rf.angle_of_attack_rad, atan2f(1.0f, 1.0f))
        || !close_float(
            rf.sideslip_angle_rad,
            atan2f(1.0f, hypotf(1.0f, 1.0f))
        ))
    {
        return EXIT_FAILURE;
    }

    const double sd = nextafter(0.0, 1.0);
    const bbtc_eb_vec3_double_t vd = {.x = sd, .y = sd, .z = sd};
    bbtc_eb_aerodynamic_angles_double_t rd = {0};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&vd, &rd)
            != BBTC_STATUS_SUCCESS
        || !close_double(rd.angle_of_attack_rad, atan2(1.0, 1.0))
        || !close_double(
            rd.sideslip_angle_rad,
            atan2(1.0, hypot(1.0, 1.0))
        ))
    {
        return EXIT_FAILURE;
    }

    const long double sl = nextafterl(0.0L, 1.0L);
    const bbtc_eb_vec3_long_double_t vl = {.x = sl, .y = sl, .z = sl};
    bbtc_eb_aerodynamic_angles_long_double_t rl = {0};

    return bbtc_eb_aerodynamic_angles_evaluate_long_double(&vl, &rl)
               == BBTC_STATUS_SUCCESS
            && close_long_double(
                rl.angle_of_attack_rad,
                atan2l(1.0L, 1.0L)
            )
            && close_long_double(
                rl.sideslip_angle_rad,
                atan2l(1.0L, hypotl(1.0L, 1.0L))
            )
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify deterministic pointer, nonfinite, and domain diagnostics.
 */
static int
test_diagnostics_and_transactional_failure(void)
{
    const bbtc_eb_vec3_double_t ordinary = {.x = 1.0};

    bbtc_eb_aerodynamic_angles_double_t result =
    {
        .angle_of_attack_rad = 9.0,
        .sideslip_angle_rad = 9.0
    };

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&ordinary, NULL)
        != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_aerodynamic_angles_evaluate_double(NULL, &result)
            != BBTC_STATUS_INVALID_ARGUMENT
        || !angles_are_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_vec3_double_t input =
    {
        .x = INFINITY,
        .y = NAN,
        .z = 0.0
    };

    result = (bbtc_eb_aerodynamic_angles_double_t)
    {
        .angle_of_attack_rad = 9.0,
        .sideslip_angle_rad = 9.0
    };

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_NAN_INPUT
        || !angles_are_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    input = (bbtc_eb_vec3_double_t)
    {
        .x = INFINITY,
        .y = 0.0,
        .z = 0.0
    };

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_NONFINITE_INPUT
        || !angles_are_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    input = (bbtc_eb_vec3_double_t){0};

    if (bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
            != BBTC_STATUS_OUTSIDE_DOMAIN
        || !angles_are_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    input = (bbtc_eb_vec3_double_t){.y = 1.0};

    return bbtc_eb_aerodynamic_angles_evaluate_double(&input, &result)
               == BBTC_STATUS_OUTSIDE_DOMAIN
            && angles_are_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Exercise ordinary float and long-double paths and generated finiteness.
 */
static int
test_other_precision_family_directions(void)
{
    const bbtc_eb_vec3_float_t vf =
    {
        .x = 3.0f,
        .y = -4.0f,
        .z = 12.0f
    };
    bbtc_eb_aerodynamic_angles_float_t rf = {0};

    if (bbtc_eb_aerodynamic_angles_evaluate_float(&vf, &rf)
            != BBTC_STATUS_SUCCESS
        || !isfinite(rf.angle_of_attack_rad)
        || !isfinite(rf.sideslip_angle_rad))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_long_double_t vl =
    {
        .x = 3.0L,
        .y = -4.0L,
        .z = 12.0L
    };
    bbtc_eb_aerodynamic_angles_long_double_t rl = {0};

    return bbtc_eb_aerodynamic_angles_evaluate_long_double(&vl, &rl)
               == BBTC_STATUS_SUCCESS
            && isfinite(rl.angle_of_attack_rad)
            && isfinite(rl.sideslip_angle_rad)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


int
main(void)
{
    if (test_forward_axis_and_signed_zero() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_ordinary_angle_directions() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_backward_axis_and_branch_cut() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_positive_scale_invariance() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_unscaled_projection_overflow_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_extremely_lateral_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_minimal_nonzero_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_diagnostics_and_transactional_failure() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_other_precision_family_directions();
}
