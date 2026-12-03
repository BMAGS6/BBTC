/**
 * @file
 * @brief Tests the EB3.1 body-frame projectile-relative-air contract.
 *
 * These tests freeze:
 *
 * - the three public native-family evaluator signatures;
 * - world/reference-to-body inverse-rotation direction;
 * - canonical +X-forward, +Y-right, +Z-down body-axis behavior;
 * - the sealed EB2.1 projectile-minus-air sign convention;
 * - identity, zero-vector, q/-q, and magnitude invariants;
 * - accepted near-unit orientation normalization without caller mutation;
 * - exact input/output-vector aliasing;
 * - deterministic null/NaN/infinity/domain diagnostic precedence;
 * - transactional exact-zero failure output;
 * - native float/double/long-double arithmetic; and
 * - protection from avoidable quaternion-rotation intermediate overflow.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stdlib.h>


typedef bbtc_status_e
(*body_relative_air_float_fn)(
    const bbtc_eb_quat_float_t*,
    const bbtc_eb_vec3_float_t*,
    bbtc_eb_vec3_float_t*
);

typedef bbtc_status_e
(*body_relative_air_double_fn)(
    const bbtc_eb_quat_double_t*,
    const bbtc_eb_vec3_double_t*,
    bbtc_eb_vec3_double_t*
);

typedef bbtc_status_e
(*body_relative_air_long_double_fn)(
    const bbtc_eb_quat_long_double_t*,
    const bbtc_eb_vec3_long_double_t*,
    bbtc_eb_vec3_long_double_t*
);


static_assert(
    _Generic(
        &bbtc_eb_body_relative_air_evaluate_float,
        body_relative_air_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_body_relative_air_evaluate_double,
        body_relative_air_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_body_relative_air_evaluate_long_double,
        body_relative_air_long_double_fn: 1,
        default: 0
    )
);


/** @brief Report whether one native-double vector is exact zero. */
static int
vec3_is_zero_double(const bbtc_eb_vec3_double_t* const value)
{
    return value->x == 0.0
        && value->y == 0.0
        && value->z == 0.0;
}


/** @brief EB3.1 frozen comparison policy for native float. */
static int
close_float(float actual, float expected)
{
    const float scale = fmaxf(1.0f, fabsf(expected));

    return fabsf(actual - expected)
        <= 256.0f * FLT_EPSILON * scale;
}


/** @brief EB3.1 frozen comparison policy for native double. */
static int
close_double(double actual, double expected)
{
    const double scale = fmax(1.0, fabs(expected));

    return fabs(actual - expected)
        <= 256.0 * DBL_EPSILON * scale;
}


/** @brief EB3.1 frozen comparison policy for native long double. */
static int
close_long_double(long double actual, long double expected)
{
    const long double scale = fmaxl(1.0L, fabsl(expected));

    return fabsl(actual - expected)
        <= 256.0L * LDBL_EPSILON * scale;
}


/** @brief Compare all native-double vector components under EB3.1 policy. */
static int
vec3_close_double(
    bbtc_eb_vec3_double_t actual,
    bbtc_eb_vec3_double_t expected
)
{
    return close_double(actual.x, expected.x)
        && close_double(actual.y, expected.y)
        && close_double(actual.z, expected.z);
}


/**
 * @brief Verify identity, exact zero, and exact in-place aliasing behavior.
 */
static int
test_identity_zero_and_aliasing(void)
{
    const bbtc_eb_quat_double_t identity =
    {
        .x = 0.0,
        .y = 0.0,
        .z = 0.0,
        .w = 1.0
    };

    const bbtc_eb_vec3_double_t input =
    {
        .x = 1.0,
        .y = -2.0,
        .z = 4.0
    };

    bbtc_eb_vec3_double_t output = {0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &identity,
            &input,
            &output
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    /*
     * Powers of two make this an exact identity check with no tolerance.
     */
    if (output.x != input.x
        || output.y != input.y
        || output.z != input.z)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_double_t zero = {0};

    output = (bbtc_eb_vec3_double_t)
    {
        .x = 9.0,
        .y = 9.0,
        .z = 9.0
    };

    if (bbtc_eb_body_relative_air_evaluate_double(
            &identity,
            &zero,
            &output
        ) != BBTC_STATUS_SUCCESS
        || !vec3_is_zero_double(&output))
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_vec3_double_t aliased =
    {
        .x = 1.0,
        .y = -2.0,
        .z = 4.0
    };

    if (bbtc_eb_body_relative_air_evaluate_double(
            &identity,
            &aliased,
            &aliased
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return aliased.x == 1.0
            && aliased.y == -2.0
            && aliased.z == 4.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify identity preserves extreme finite component dynamic range.
 *
 * A generic max-component scaling path can erase the smallest component when
 * another component is near the scalar family's maximum. Physical identity
 * rotation must instead preserve every component exactly.
 */
static int
test_extreme_dynamic_range_identity(void)
{
    const bbtc_eb_quat_float_t qf = {.w = 1.0f};
    const bbtc_eb_vec3_float_t vf =
    {
        .x = nextafterf(0.0f, 1.0f),
        .y = 0.75f * FLT_MAX,
        .z = -1.0f
    };
    bbtc_eb_vec3_float_t rf = {0};

    if (bbtc_eb_body_relative_air_evaluate_float(
            &qf,
            &vf,
            &rf
        ) != BBTC_STATUS_SUCCESS
        || rf.x != vf.x
        || rf.y != vf.y
        || rf.z != vf.z)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_double_t qd = {.w = -1.0};
    const bbtc_eb_vec3_double_t vd =
    {
        .x = nextafter(0.0, 1.0),
        .y = 0.75 * DBL_MAX,
        .z = -1.0
    };
    bbtc_eb_vec3_double_t rd = {0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &qd,
            &vd,
            &rd
        ) != BBTC_STATUS_SUCCESS
        || rd.x != vd.x
        || rd.y != vd.y
        || rd.z != vd.z)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_long_double_t ql = {.w = 1.0L};
    const bbtc_eb_vec3_long_double_t vl =
    {
        .x = nextafterl(0.0L, 1.0L),
        .y = 0.75L * LDBL_MAX,
        .z = -1.0L
    };
    bbtc_eb_vec3_long_double_t rl = {0};

    return bbtc_eb_body_relative_air_evaluate_long_double(
               &ql,
               &vl,
               &rl
           ) == BBTC_STATUS_SUCCESS
            && rl.x == vl.x
            && rl.y == vl.y
            && rl.z == vl.z
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Preserve extreme dynamic range through an exact non-identity rotation.
 *
 * q_WB = (0.5, 0.5, 0.5, 0.5) is exactly unit and its inverse maps
 *
 *     (x, y, z)_W -> (y, z, x)_B
 *
 * exactly. A whole-vector max-component scaling strategy would underflow the
 * smallest and ordinary-sized components before rotation when another
 * component is near the family maximum.
 */
static int
test_extreme_dynamic_range_permutation_all_families(void)
{
    const bbtc_eb_quat_float_t qf =
    {
        .x = 0.5f,
        .y = 0.5f,
        .z = 0.5f,
        .w = 0.5f
    };
    const bbtc_eb_vec3_float_t vf =
    {
        .x = nextafterf(0.0f, 1.0f),
        .y = 0.75f * FLT_MAX,
        .z = -1.0f
    };
    bbtc_eb_vec3_float_t rf = {0};

    if (bbtc_eb_body_relative_air_evaluate_float(&qf, &vf, &rf)
            != BBTC_STATUS_SUCCESS
        || rf.x != vf.y
        || rf.y != vf.z
        || rf.z != vf.x)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_double_t qd =
    {
        .x = 0.5,
        .y = 0.5,
        .z = 0.5,
        .w = 0.5
    };
    const bbtc_eb_vec3_double_t vd =
    {
        .x = nextafter(0.0, 1.0),
        .y = 0.75 * DBL_MAX,
        .z = -1.0
    };
    bbtc_eb_vec3_double_t rd = {0};

    if (bbtc_eb_body_relative_air_evaluate_double(&qd, &vd, &rd)
            != BBTC_STATUS_SUCCESS
        || rd.x != vd.y
        || rd.y != vd.z
        || rd.z != vd.x)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_long_double_t ql =
    {
        .x = 0.5L,
        .y = 0.5L,
        .z = 0.5L,
        .w = 0.5L
    };
    const bbtc_eb_vec3_long_double_t vl =
    {
        .x = nextafterl(0.0L, 1.0L),
        .y = 0.75L * LDBL_MAX,
        .z = -1.0L
    };
    bbtc_eb_vec3_long_double_t rl = {0};

    return bbtc_eb_body_relative_air_evaluate_long_double(&ql, &vl, &rl)
               == BBTC_STATUS_SUCCESS
            && rl.x == vl.y
            && rl.y == vl.z
            && rl.z == vl.x
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify inverse world-to-body direction for all canonical ±90° axes.
 *
 * q_WB is body-to-world. EB3.1 must therefore rotate world-to-body using its
 * inverse/conjugate, not accidentally apply q_WB in the forward direction.
 */
static int
test_canonical_inverse_rotations(void)
{
    const double s = sqrt(0.5);

    bbtc_eb_quat_double_t orientation = {0};
    bbtc_eb_vec3_double_t input = {0};
    bbtc_eb_vec3_double_t expected = {0};
    bbtc_eb_vec3_double_t output = {0};

    /* +90 degrees about +X: world +Z corresponds to body +Y. */
    orientation = (bbtc_eb_quat_double_t)
    {
        .x = s,
        .w = s
    };
    input = (bbtc_eb_vec3_double_t){.z = 1.0};
    expected = (bbtc_eb_vec3_double_t){.y = 1.0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &output
        ) != BBTC_STATUS_SUCCESS
        || !vec3_close_double(output, expected))
    {
        return EXIT_FAILURE;
    }

    /* -90 degrees about +X: world +Z corresponds to body -Y. */
    orientation = (bbtc_eb_quat_double_t)
    {
        .x = -s,
        .w = s
    };
    input = (bbtc_eb_vec3_double_t){.z = 1.0};
    expected = (bbtc_eb_vec3_double_t){.y = -1.0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &output
        ) != BBTC_STATUS_SUCCESS
        || !vec3_close_double(output, expected))
    {
        return EXIT_FAILURE;
    }

    /* +90 degrees about +Y: world +X corresponds to body +Z. */
    orientation = (bbtc_eb_quat_double_t)
    {
        .y = s,
        .w = s
    };
    input = (bbtc_eb_vec3_double_t){.x = 1.0};
    expected = (bbtc_eb_vec3_double_t){.z = 1.0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &output
        ) != BBTC_STATUS_SUCCESS
        || !vec3_close_double(output, expected))
    {
        return EXIT_FAILURE;
    }

    /* -90 degrees about +Y: world +X corresponds to body -Z. */
    orientation = (bbtc_eb_quat_double_t)
    {
        .y = -s,
        .w = s
    };
    input = (bbtc_eb_vec3_double_t){.x = 1.0};
    expected = (bbtc_eb_vec3_double_t){.z = -1.0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &output
        ) != BBTC_STATUS_SUCCESS
        || !vec3_close_double(output, expected))
    {
        return EXIT_FAILURE;
    }

    /* +90 degrees about +Z: world +Y corresponds to body +X. */
    orientation = (bbtc_eb_quat_double_t)
    {
        .z = s,
        .w = s
    };
    input = (bbtc_eb_vec3_double_t){.y = 1.0};
    expected = (bbtc_eb_vec3_double_t){.x = 1.0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &output
        ) != BBTC_STATUS_SUCCESS
        || !vec3_close_double(output, expected))
    {
        return EXIT_FAILURE;
    }

    /* -90 degrees about +Z: world +Y corresponds to body -X. */
    orientation = (bbtc_eb_quat_double_t)
    {
        .z = -s,
        .w = s
    };
    input = (bbtc_eb_vec3_double_t){.y = 1.0};
    expected = (bbtc_eb_vec3_double_t){.x = -1.0};

    return bbtc_eb_body_relative_air_evaluate_double(
               &orientation,
               &input,
               &output
           ) == BBTC_STATUS_SUCCESS
            && vec3_close_double(output, expected)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify mixed-sign vector behavior and q/-q physical equivalence.
 */
static int
test_mixed_vector_and_quaternion_sign_equivalence(void)
{
    const double s = sqrt(0.5);

    const bbtc_eb_quat_double_t orientation =
    {
        .x = 0.0,
        .y = 0.0,
        .z = s,
        .w = s
    };

    const bbtc_eb_quat_double_t negated_orientation =
    {
        .x = -orientation.x,
        .y = -orientation.y,
        .z = -orientation.z,
        .w = -orientation.w
    };

    const bbtc_eb_vec3_double_t input =
    {
        .x = 3.0,
        .y = 4.0,
        .z = -5.0
    };

    /*
     * q_WB is +90 degrees about +Z. Its inverse is -90 degrees, so:
     *
     *     (x, y, z)_W -> (y, -x, z)_B
     */
    const bbtc_eb_vec3_double_t expected =
    {
        .x = 4.0,
        .y = -3.0,
        .z = -5.0
    };

    bbtc_eb_vec3_double_t first = {0};
    bbtc_eb_vec3_double_t second = {0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &first
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_body_relative_air_evaluate_double(
            &negated_orientation,
            &input,
            &second
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return vec3_close_double(first, expected)
            && vec3_close_double(second, expected)
            && vec3_close_double(first, second)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify magnitude preservation in all three native precision families.
 */
static int
test_magnitude_invariance_all_families(void)
{
    const float sf = sqrtf(0.5f);
    const bbtc_eb_quat_float_t qf =
    {
        .z = sf,
        .w = sf
    };
    const bbtc_eb_vec3_float_t vf =
    {
        .x = 3.0f,
        .y = -4.0f,
        .z = 12.0f
    };
    bbtc_eb_vec3_float_t rf = {0};

    if (bbtc_eb_body_relative_air_evaluate_float(
            &qf,
            &vf,
            &rf
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const float input_norm_f = hypotf(hypotf(vf.x, vf.y), vf.z);
    const float output_norm_f = hypotf(hypotf(rf.x, rf.y), rf.z);

    if (!close_float(output_norm_f, input_norm_f))
        return EXIT_FAILURE;

    const double sd = sqrt(0.5);
    const bbtc_eb_quat_double_t qd =
    {
        .y = sd,
        .w = sd
    };
    const bbtc_eb_vec3_double_t vd =
    {
        .x = 3.0,
        .y = -4.0,
        .z = 12.0
    };
    bbtc_eb_vec3_double_t rd = {0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &qd,
            &vd,
            &rd
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const double input_norm_d = hypot(hypot(vd.x, vd.y), vd.z);
    const double output_norm_d = hypot(hypot(rd.x, rd.y), rd.z);

    if (!close_double(output_norm_d, input_norm_d))
        return EXIT_FAILURE;

    const long double sl = sqrtl(0.5L);
    const bbtc_eb_quat_long_double_t ql =
    {
        .x = sl,
        .w = sl
    };
    const bbtc_eb_vec3_long_double_t vl =
    {
        .x = 3.0L,
        .y = -4.0L,
        .z = 12.0L
    };
    bbtc_eb_vec3_long_double_t rl = {0};

    if (bbtc_eb_body_relative_air_evaluate_long_double(
            &ql,
            &vl,
            &rl
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const long double input_norm_l =
        hypotl(hypotl(vl.x, vl.y), vl.z);
    const long double output_norm_l =
        hypotl(hypotl(rl.x, rl.y), rl.z);

    return close_long_double(output_norm_l, input_norm_l)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify accepted near-unit normalization and read-only caller inputs.
 */
static int
test_near_unit_normalization_and_input_immutability(void)
{
    bbtc_eb_quat_double_t orientation =
    {
        .x = 0.0,
        .y = 0.0,
        .z = 0.0,
        .w = 1.0 + 16.0 * (double)FLT_EPSILON
    };

    bbtc_eb_vec3_double_t input =
    {
        .x = 1.0,
        .y = -2.0,
        .z = 4.0
    };

    const bbtc_eb_quat_double_t orientation_before = orientation;
    const bbtc_eb_vec3_double_t input_before = input;

    bbtc_eb_vec3_double_t output = {0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &output
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return output.x == input_before.x
            && output.y == input_before.y
            && output.z == input_before.z
            && orientation.x == orientation_before.x
            && orientation.y == orientation_before.y
            && orientation.z == orientation_before.z
            && orientation.w == orientation_before.w
            && input.x == input_before.x
            && input.y == input_before.y
            && input.z == input_before.z
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify quaternion-domain rejection and transactional failure output.
 */
static int
test_orientation_domain_rejection(void)
{
    const bbtc_eb_vec3_double_t input =
    {
        .x = 1.0,
        .y = 2.0,
        .z = 3.0
    };

    bbtc_eb_vec3_double_t output =
    {
        .x = 9.0,
        .y = 9.0,
        .z = 9.0
    };

    const bbtc_eb_quat_double_t zero_orientation = {0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &zero_orientation,
            &input,
            &output
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !vec3_is_zero_double(&output))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_double_t outside_orientation =
    {
        .x = 0.0,
        .y = 0.0,
        .z = 0.0,
        .w = 1.0 + 64.0 * (double)FLT_EPSILON
    };

    output = (bbtc_eb_vec3_double_t)
    {
        .x = 9.0,
        .y = 9.0,
        .z = 9.0
    };

    if (bbtc_eb_body_relative_air_evaluate_double(
            &outside_orientation,
            &input,
            &output
        ) != BBTC_STATUS_OUTSIDE_DOMAIN
        || !vec3_is_zero_double(&output))
    {
        return EXIT_FAILURE;
    }

    /*
     * Failure with exact input/output aliasing still leaves caller output
     * exact-zero after the complete input was first preserved locally.
     */
    bbtc_eb_vec3_double_t aliased =
    {
        .x = 1.0,
        .y = 2.0,
        .z = 3.0
    };

    return bbtc_eb_body_relative_air_evaluate_double(
               &zero_orientation,
               &aliased,
               &aliased
           ) == BBTC_STATUS_OUTSIDE_DOMAIN
            && vec3_is_zero_double(&aliased)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify null behavior and global NaN-before-infinity precedence.
 */
static int
test_diagnostic_precedence(void)
{
    bbtc_eb_quat_double_t orientation =
    {
        .w = 1.0
    };
    bbtc_eb_vec3_double_t input =
    {
        .x = 1.0
    };
    bbtc_eb_vec3_double_t output =
    {
        .x = 9.0,
        .y = 9.0,
        .z = 9.0
    };

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            NULL
        ) != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_body_relative_air_evaluate_double(
            NULL,
            &input,
            &output
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !vec3_is_zero_double(&output))
    {
        return EXIT_FAILURE;
    }

    output = (bbtc_eb_vec3_double_t){.x = 9.0, .y = 9.0, .z = 9.0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            NULL,
            &output
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !vec3_is_zero_double(&output))
    {
        return EXIT_FAILURE;
    }

    orientation = (bbtc_eb_quat_double_t)
    {
        .x = INFINITY,
        .w = 1.0
    };
    input = (bbtc_eb_vec3_double_t)
    {
        .y = NAN
    };

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &output
        ) != BBTC_STATUS_NAN_INPUT
        || !vec3_is_zero_double(&output))
    {
        return EXIT_FAILURE;
    }

    orientation = (bbtc_eb_quat_double_t)
    {
        .x = NAN,
        .w = 1.0
    };
    input = (bbtc_eb_vec3_double_t)
    {
        .y = INFINITY
    };

    if (bbtc_eb_body_relative_air_evaluate_double(
            &orientation,
            &input,
            &output
        ) != BBTC_STATUS_NAN_INPUT
        || !vec3_is_zero_double(&output))
    {
        return EXIT_FAILURE;
    }

    orientation = (bbtc_eb_quat_double_t)
    {
        .x = INFINITY,
        .w = 1.0
    };
    input = (bbtc_eb_vec3_double_t){.x = 1.0};

    return bbtc_eb_body_relative_air_evaluate_double(
               &orientation,
               &input,
               &output
           ) == BBTC_STATUS_NONFINITE_INPUT
            && vec3_is_zero_double(&output)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify robust high-magnitude 180-degree rotation in every family.
 *
 * With q_WB = (1,0,0,0), the inverse is the same physical 180-degree +X
 * rotation. An unscaled optimized rotation computes a temporary -2*y term.
 * Choosing y = 0.75 * MAX therefore overflows that temporary even though the
 * correct final component -y is representable.
 */
static int
test_avoidable_intermediate_overflow_all_families(void)
{
    const bbtc_eb_quat_float_t qf = {.x = 1.0f};
    const bbtc_eb_vec3_float_t vf =
    {
        .y = 0.75f * FLT_MAX
    };
    bbtc_eb_vec3_float_t rf = {0};

    if (bbtc_eb_body_relative_air_evaluate_float(
            &qf,
            &vf,
            &rf
        ) != BBTC_STATUS_SUCCESS
        || rf.x != 0.0f
        || rf.y != -vf.y
        || rf.z != 0.0f)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_double_t qd = {.x = 1.0};
    const bbtc_eb_vec3_double_t vd =
    {
        .y = 0.75 * DBL_MAX
    };
    bbtc_eb_vec3_double_t rd = {0};

    if (bbtc_eb_body_relative_air_evaluate_double(
            &qd,
            &vd,
            &rd
        ) != BBTC_STATUS_SUCCESS
        || rd.x != 0.0
        || rd.y != -vd.y
        || rd.z != 0.0)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_quat_long_double_t ql = {.x = 1.0L};
    const bbtc_eb_vec3_long_double_t vl =
    {
        .y = 0.75L * LDBL_MAX
    };
    bbtc_eb_vec3_long_double_t rl = {0};

    return bbtc_eb_body_relative_air_evaluate_long_double(
               &ql,
               &vl,
               &rl
           ) == BBTC_STATUS_SUCCESS
            && rl.x == 0.0L
            && rl.y == -vl.y
            && rl.z == 0.0L
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify true nonrepresentable rotated output is numerical failure.
 *
 * A +45-degree q_WB produces a -45-degree world-to-body transform. Rotating
 * (DBL_MAX, DBL_MAX, 0) therefore requires an X component of
 * sqrt(2) * DBL_MAX, which cannot be represented as double.
 */
static int
test_true_final_overflow(void)
{
    const bbtc_eb_quat_double_t orientation =
    {
        .z = 0.38268343236508977173,
        .w = 0.92387953251128675613
    };

    const bbtc_eb_vec3_double_t input =
    {
        .x = DBL_MAX,
        .y = DBL_MAX,
        .z = 0.0
    };

    bbtc_eb_vec3_double_t output =
    {
        .x = 9.0,
        .y = 9.0,
        .z = 9.0
    };

    return bbtc_eb_body_relative_air_evaluate_double(
               &orientation,
               &input,
               &output
           ) == BBTC_STATUS_NUMERICAL_FAILURE
            && vec3_is_zero_double(&output)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Exercise ordinary float and long-double world-to-body paths.
 */
static int
test_other_precision_family_directions(void)
{
    const float sf = sqrtf(0.5f);
    const bbtc_eb_quat_float_t qf =
    {
        .z = sf,
        .w = sf
    };
    const bbtc_eb_vec3_float_t vf =
    {
        .x = 3.0f,
        .y = 4.0f,
        .z = -5.0f
    };
    bbtc_eb_vec3_float_t rf = {0};

    if (bbtc_eb_body_relative_air_evaluate_float(
            &qf,
            &vf,
            &rf
        ) != BBTC_STATUS_SUCCESS
        || !close_float(rf.x, 4.0f)
        || !close_float(rf.y, -3.0f)
        || !close_float(rf.z, -5.0f))
    {
        return EXIT_FAILURE;
    }

    const long double sl = sqrtl(0.5L);
    const bbtc_eb_quat_long_double_t ql =
    {
        .z = sl,
        .w = sl
    };
    const bbtc_eb_vec3_long_double_t vl =
    {
        .x = 3.0L,
        .y = 4.0L,
        .z = -5.0L
    };
    bbtc_eb_vec3_long_double_t rl = {0};

    return bbtc_eb_body_relative_air_evaluate_long_double(
               &ql,
               &vl,
               &rl
           ) == BBTC_STATUS_SUCCESS
            && close_long_double(rl.x, 4.0L)
            && close_long_double(rl.y, -3.0L)
            && close_long_double(rl.z, -5.0L)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


int
main(void)
{
    if (test_identity_zero_and_aliasing() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_extreme_dynamic_range_identity() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_extreme_dynamic_range_permutation_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_canonical_inverse_rotations() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_mixed_vector_and_quaternion_sign_equivalence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_magnitude_invariance_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_near_unit_normalization_and_input_immutability() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_orientation_domain_rejection() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_diagnostic_precedence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_avoidable_intermediate_overflow_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_true_final_overflow() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_other_precision_family_directions();
}
