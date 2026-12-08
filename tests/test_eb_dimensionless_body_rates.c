/**
 * @file test_eb_dimensionless_body_rates.c
 * @brief EB4.1 dimensionless body-rate kinematics validation.
 *
 * This file validates the standalone EB4.1 kinematic primitive only. The
 * independent torque-free EB1.1/RK4 gyroscopic oracle required for final
 * implementation certification is intentionally a later implementation slice.
 *
 * The tests here focus on the harder part of the primitive: exact public API
 * shape, deterministic diagnostics, canonical zero, scale invariants, and
 * representability behavior near native floating-point range boundaries.
 */

#include <bbtc/external_ballistics/dimensionless_body_rates.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


typedef bbtc_status_e (*bbtc_test_dimensionless_body_rates_float_fn)(
    const bbtc_eb_vec3_float_t*,
    float,
    float,
    bbtc_eb_dimensionless_body_rates_float_t*
);

typedef bbtc_status_e (*bbtc_test_dimensionless_body_rates_double_fn)(
    const bbtc_eb_vec3_double_t*,
    double,
    double,
    bbtc_eb_dimensionless_body_rates_double_t*
);

typedef bbtc_status_e (*bbtc_test_dimensionless_body_rates_long_double_fn)(
    const bbtc_eb_vec3_long_double_t*,
    long double,
    long double,
    bbtc_eb_dimensionless_body_rates_long_double_t*
);


_Static_assert(
    _Generic(
        &bbtc_eb_dimensionless_body_rates_evaluate_float,
        bbtc_test_dimensionless_body_rates_float_fn: 1,
        default: 0
    ),
    "float EB4.1 evaluator must use the frozen public signature"
);

_Static_assert(
    _Generic(
        &bbtc_eb_dimensionless_body_rates_evaluate_double,
        bbtc_test_dimensionless_body_rates_double_fn: 1,
        default: 0
    ),
    "double EB4.1 evaluator must use the frozen public signature"
);

_Static_assert(
    _Generic(
        &bbtc_eb_dimensionless_body_rates_evaluate_long_double,
        bbtc_test_dimensionless_body_rates_long_double_fn: 1,
        default: 0
    ),
    "long-double EB4.1 evaluator must use the frozen public signature"
);


_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_float_t*)0)->spin_rate_parameter,
        float: 1,
        default: 0
    ),
    "float EB4.1 spin field must remain native float"
);

_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_float_t*)0)->pitch_rate_parameter,
        float: 1,
        default: 0
    ),
    "float EB4.1 pitch field must remain native float"
);

_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_float_t*)0)->yaw_rate_parameter,
        float: 1,
        default: 0
    ),
    "float EB4.1 yaw field must remain native float"
);

_Static_assert(
    offsetof(bbtc_eb_dimensionless_body_rates_float_t, spin_rate_parameter)
        < offsetof(
            bbtc_eb_dimensionless_body_rates_float_t,
            pitch_rate_parameter
        ),
    "float EB4.1 spin field must precede pitch"
);

_Static_assert(
    offsetof(bbtc_eb_dimensionless_body_rates_float_t, pitch_rate_parameter)
        < offsetof(
            bbtc_eb_dimensionless_body_rates_float_t,
            yaw_rate_parameter
        ),
    "float EB4.1 pitch field must precede yaw"
);

_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_double_t*)0)->spin_rate_parameter,
        double: 1,
        default: 0
    ),
    "double EB4.1 spin field must remain native double"
);

_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_double_t*)0)->pitch_rate_parameter,
        double: 1,
        default: 0
    ),
    "double EB4.1 pitch field must remain native double"
);

_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_double_t*)0)->yaw_rate_parameter,
        double: 1,
        default: 0
    ),
    "double EB4.1 yaw field must remain native double"
);

_Static_assert(
    offsetof(bbtc_eb_dimensionless_body_rates_double_t, spin_rate_parameter)
        < offsetof(
            bbtc_eb_dimensionless_body_rates_double_t,
            pitch_rate_parameter
        ),
    "double EB4.1 spin field must precede pitch"
);

_Static_assert(
    offsetof(bbtc_eb_dimensionless_body_rates_double_t, pitch_rate_parameter)
        < offsetof(
            bbtc_eb_dimensionless_body_rates_double_t,
            yaw_rate_parameter
        ),
    "double EB4.1 pitch field must precede yaw"
);

_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_long_double_t*)0)
            ->spin_rate_parameter,
        long double: 1,
        default: 0
    ),
    "long-double EB4.1 spin field must remain native long double"
);

_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_long_double_t*)0)
            ->pitch_rate_parameter,
        long double: 1,
        default: 0
    ),
    "long-double EB4.1 pitch field must remain native long double"
);

_Static_assert(
    _Generic(
        ((bbtc_eb_dimensionless_body_rates_long_double_t*)0)
            ->yaw_rate_parameter,
        long double: 1,
        default: 0
    ),
    "long-double EB4.1 yaw field must remain native long double"
);

_Static_assert(
    offsetof(
        bbtc_eb_dimensionless_body_rates_long_double_t,
        spin_rate_parameter
    ) < offsetof(
        bbtc_eb_dimensionless_body_rates_long_double_t,
        pitch_rate_parameter
    ),
    "long-double EB4.1 spin field must precede pitch"
);

_Static_assert(
    offsetof(
        bbtc_eb_dimensionless_body_rates_long_double_t,
        pitch_rate_parameter
    ) < offsetof(
        bbtc_eb_dimensionless_body_rates_long_double_t,
        yaw_rate_parameter
    ),
    "long-double EB4.1 pitch field must precede yaw"
);


static int
result_is_zero_float(const bbtc_eb_dimensionless_body_rates_float_t* const result)
{
    return result->spin_rate_parameter == 0.0f
        && !signbit(result->spin_rate_parameter)
        && result->pitch_rate_parameter == 0.0f
        && !signbit(result->pitch_rate_parameter)
        && result->yaw_rate_parameter == 0.0f
        && !signbit(result->yaw_rate_parameter);
}


static int
result_is_zero_double(const bbtc_eb_dimensionless_body_rates_double_t* const result)
{
    return result->spin_rate_parameter == 0.0
        && !signbit(result->spin_rate_parameter)
        && result->pitch_rate_parameter == 0.0
        && !signbit(result->pitch_rate_parameter)
        && result->yaw_rate_parameter == 0.0
        && !signbit(result->yaw_rate_parameter);
}


static int
result_is_zero_long_double(
    const bbtc_eb_dimensionless_body_rates_long_double_t* const result
)
{
    return result->spin_rate_parameter == 0.0L
        && !signbit(result->spin_rate_parameter)
        && result->pitch_rate_parameter == 0.0L
        && !signbit(result->pitch_rate_parameter)
        && result->yaw_rate_parameter == 0.0L
        && !signbit(result->yaw_rate_parameter);
}


/**
 * @brief Matching-family comparison for ordinary non-exact float fixtures.
 *
 * EB4.1 does not require one universal compound-expression rounding order. A
 * small symmetric tolerance therefore admits harmless last-bit differences
 * while remaining far tighter than any sign, formula, or factor-of-two error.
 */
static int
nearly_equal_float(const float a, const float b)
{
    const float scale = fmaxf(1.0f, fmaxf(fabsf(a), fabsf(b)));
    return fabsf(a - b) <= 16.0f * FLT_EPSILON * scale;
}


/** @brief Matching-family comparison for ordinary non-exact double fixtures. */
static int
nearly_equal_double(const double a, const double b)
{
    const double scale = fmax(1.0, fmax(fabs(a), fabs(b)));
    return fabs(a - b) <= 16.0 * DBL_EPSILON * scale;
}


/** @brief Matching-family comparison for non-exact long-double fixtures. */
static int
nearly_equal_long_double(const long double a, const long double b)
{
    const long double scale = fmaxl(1.0L, fmaxl(fabsl(a), fabsl(b)));
    return fabsl(a - b) <= 16.0L * LDBL_EPSILON * scale;
}


/**
 * @brief Validate the frozen exact binary fixture in all native families.
 */
static int
test_exact_fixture_all_families(void)
{
    const bbtc_eb_vec3_float_t omega_f =
    {
        .x = 4.0f,
        .y = -2.0f,
        .z = 1.0f
    };
    bbtc_eb_dimensionless_body_rates_float_t result_f = {0};

    if (bbtc_eb_dimensionless_body_rates_evaluate_float(
            &omega_f,
            0.5f,
            2.0f,
            &result_f
        ) != BBTC_STATUS_SUCCESS
        || result_f.spin_rate_parameter != 0.5f
        || result_f.pitch_rate_parameter != -0.25f
        || result_f.yaw_rate_parameter != 0.125f)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_double_t omega_d =
    {
        .x = 4.0,
        .y = -2.0,
        .z = 1.0
    };
    bbtc_eb_dimensionless_body_rates_double_t result_d = {0};

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega_d,
            0.5,
            2.0,
            &result_d
        ) != BBTC_STATUS_SUCCESS
        || result_d.spin_rate_parameter != 0.5
        || result_d.pitch_rate_parameter != -0.25
        || result_d.yaw_rate_parameter != 0.125)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_long_double_t omega_l =
    {
        .x = 4.0L,
        .y = -2.0L,
        .z = 1.0L
    };
    bbtc_eb_dimensionless_body_rates_long_double_t result_l = {0};

    return bbtc_eb_dimensionless_body_rates_evaluate_long_double(
               &omega_l,
               0.5L,
               2.0L,
               &result_l
           ) == BBTC_STATUS_SUCCESS
            && result_l.spin_rate_parameter == 0.5L
            && result_l.pitch_rate_parameter == -0.25L
            && result_l.yaw_rate_parameter == 0.125L
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Validate an ordinary non-exact fixture with native-family tolerances.
 *
 * The decimal inputs intentionally avoid an exactly representable binary
 * quotient. Expected values are independent decimal constants for the real
 * quantity `(3 * 0.1) / (2 * 7) = 3/140` and its sign/scaled companions.
 */
static int
test_nonexact_fixture_all_families(void)
{
    const bbtc_eb_vec3_float_t omega_f =
    {
        .x = 3.0f,
        .y = -6.0f,
        .z = 1.5f
    };
    bbtc_eb_dimensionless_body_rates_float_t result_f = {0};

    if (bbtc_eb_dimensionless_body_rates_evaluate_float(
            &omega_f, 0.1f, 7.0f, &result_f
        ) != BBTC_STATUS_SUCCESS
        || !nearly_equal_float(result_f.spin_rate_parameter, 0.02142857142857143f)
        || !nearly_equal_float(result_f.pitch_rate_parameter, -0.04285714285714286f)
        || !nearly_equal_float(result_f.yaw_rate_parameter, 0.010714285714285714f))
        return EXIT_FAILURE;

    const bbtc_eb_vec3_double_t omega_d =
    {
        .x = 3.0,
        .y = -6.0,
        .z = 1.5
    };
    bbtc_eb_dimensionless_body_rates_double_t result_d = {0};

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega_d, 0.1, 7.0, &result_d
        ) != BBTC_STATUS_SUCCESS
        || !nearly_equal_double(
            result_d.spin_rate_parameter,
            0.0214285714285714285714285714285714
        )
        || !nearly_equal_double(
            result_d.pitch_rate_parameter,
            -0.0428571428571428571428571428571429
        )
        || !nearly_equal_double(
            result_d.yaw_rate_parameter,
            0.0107142857142857142857142857142857
        ))
        return EXIT_FAILURE;

    const bbtc_eb_vec3_long_double_t omega_l =
    {
        .x = 3.0L,
        .y = -6.0L,
        .z = 1.5L
    };
    bbtc_eb_dimensionless_body_rates_long_double_t result_l = {0};

    return bbtc_eb_dimensionless_body_rates_evaluate_long_double(
               &omega_l, 0.1L, 7.0L, &result_l
           ) == BBTC_STATUS_SUCCESS
            && nearly_equal_long_double(
                result_l.spin_rate_parameter,
                0.0214285714285714285714285714285714L
            )
            && nearly_equal_long_double(
                result_l.pitch_rate_parameter,
                -0.0428571428571428571428571428571429L
            )
            && nearly_equal_long_double(
                result_l.yaw_rate_parameter,
                0.0107142857142857142857142857142857L
            )
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Validate pointer, NaN, infinity, domain, and fail-closed precedence.
 *
 * The contract requires NaN classification for every caller scalar/component
 * location, not merely one representative field. These cases deliberately
 * reuse nonzero output storage so a failure that forgets to restore the
 * transactional zero record is visible.
 */
static int
test_diagnostic_precedence(void)
{
    const bbtc_eb_vec3_double_t valid_omega =
    {
        .x = 1.0,
        .y = 2.0,
        .z = 3.0
    };
    bbtc_eb_dimensionless_body_rates_double_t result =
    {
        .spin_rate_parameter = 11.0,
        .pitch_rate_parameter = 12.0,
        .yaw_rate_parameter = 13.0
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &valid_omega,
            1.0,
            1.0,
            NULL
        ) != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            NULL,
            1.0,
            1.0,
            &result
        ) != BBTC_STATUS_INVALID_ARGUMENT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    /* Global NaN precedence must not depend on field order. */
    bbtc_eb_vec3_double_t invalid_omega = valid_omega;
    invalid_omega.x = INFINITY;
    invalid_omega.z = NAN;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &invalid_omega,
            1.0,
            1.0,
            &result
        ) != BBTC_STATUS_NAN_INPUT
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    invalid_omega = valid_omega;
    invalid_omega.x = NAN;
    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &invalid_omega, 1.0, 1.0, &result
        ) != BBTC_STATUS_NAN_INPUT || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    invalid_omega = valid_omega;
    invalid_omega.y = NAN;
    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &invalid_omega, 1.0, 1.0, &result
        ) != BBTC_STATUS_NAN_INPUT || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    invalid_omega = valid_omega;
    invalid_omega.z = NAN;
    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &invalid_omega, 1.0, 1.0, &result
        ) != BBTC_STATUS_NAN_INPUT || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &valid_omega, NAN, 1.0, &result
        ) != BBTC_STATUS_NAN_INPUT || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &valid_omega, 1.0, NAN, &result
        ) != BBTC_STATUS_NAN_INPUT || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    invalid_omega = valid_omega;
    invalid_omega.x = INFINITY;
    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &invalid_omega, 1.0, 1.0, &result
        ) != BBTC_STATUS_NONFINITE_INPUT || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &valid_omega, 1.0, -INFINITY, &result
        ) != BBTC_STATUS_NONFINITE_INPUT || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &valid_omega, 0.0, 1.0, &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &valid_omega, -1.0, 1.0, &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &valid_omega, 1.0, 0.0, &result
        ) != BBTC_STATUS_OUTSIDE_DOMAIN || !result_is_zero_double(&result))
        return EXIT_FAILURE;

    return bbtc_eb_dimensionless_body_rates_evaluate_double(
               &valid_omega, 1.0, -1.0, &result
           ) == BBTC_STATUS_OUTSIDE_DOMAIN
            && result_is_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}

/**
 * @brief Prove zero components remain canonical +0 under extreme valid scale.
 */
static int
test_zero_component_canonicalization(void)
{
    const bbtc_eb_vec3_float_t omega_f =
    {
        .x = -0.0f,
        .y = 0.0f,
        .z = -0.0f
    };
    bbtc_eb_dimensionless_body_rates_float_t result_f = {0};

    if (bbtc_eb_dimensionless_body_rates_evaluate_float(
            &omega_f,
            FLT_MAX,
            FLT_MIN,
            &result_f
        ) != BBTC_STATUS_SUCCESS
        || !result_is_zero_float(&result_f))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_double_t omega_d =
    {
        .x = -0.0,
        .y = 0.0,
        .z = -0.0
    };
    bbtc_eb_dimensionless_body_rates_double_t result_d = {0};

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega_d,
            DBL_MAX,
            DBL_MIN,
            &result_d
        ) != BBTC_STATUS_SUCCESS
        || !result_is_zero_double(&result_d))
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_long_double_t omega_l =
    {
        .x = -0.0L,
        .y = 0.0L,
        .z = -0.0L
    };
    bbtc_eb_dimensionless_body_rates_long_double_t result_l = {0};

    return bbtc_eb_dimensionless_body_rates_evaluate_long_double(
               &omega_l,
               LDBL_MAX,
               LDBL_MIN,
               &result_l
           ) == BBTC_STATUS_SUCCESS
            && result_is_zero_long_double(&result_l)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Validate odd symmetry, component independence, and common scaling.
 */
static int
test_kinematic_invariants(void)
{
    const bbtc_eb_vec3_double_t omega =
    {
        .x = 3.0,
        .y = -5.0,
        .z = 7.0
    };
    const bbtc_eb_vec3_double_t negated =
    {
        .x = -3.0,
        .y = 5.0,
        .z = -7.0
    };
    bbtc_eb_dimensionless_body_rates_double_t original = {0};
    bbtc_eb_dimensionless_body_rates_double_t opposite = {0};
    bbtc_eb_dimensionless_body_rates_double_t scaled = {0};

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega,
            2.0,
            4.0,
            &original
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_dimensionless_body_rates_evaluate_double(
            &negated,
            2.0,
            4.0,
            &opposite
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (opposite.spin_rate_parameter != -original.spin_rate_parameter
        || opposite.pitch_rate_parameter != -original.pitch_rate_parameter
        || opposite.yaw_rate_parameter != -original.yaw_rate_parameter)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_double_t scaled_omega =
    {
        .x = 24.0,
        .y = -40.0,
        .z = 56.0
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &scaled_omega,
            2.0,
            32.0,
            &scaled
        ) != BBTC_STATUS_SUCCESS
        || scaled.spin_rate_parameter != original.spin_rate_parameter
        || scaled.pitch_rate_parameter != original.pitch_rate_parameter
        || scaled.yaw_rate_parameter != original.yaw_rate_parameter)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_vec3_double_t spin_only = {.x = 8.0};
    const bbtc_eb_vec3_double_t pitch_only = {.y = 8.0};
    const bbtc_eb_vec3_double_t yaw_only = {.z = 8.0};
    bbtc_eb_dimensionless_body_rates_double_t basis = {0};

    /*
     * Each basis-axis request must affect exactly its corresponding public
     * output. This freezes component independence rather than merely assuming
     * it from one mixed-vector fixture.
     */
    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &spin_only, 1.0, 4.0, &basis
        ) != BBTC_STATUS_SUCCESS
        || basis.spin_rate_parameter != 1.0
        || basis.pitch_rate_parameter != 0.0
        || signbit(basis.pitch_rate_parameter)
        || basis.yaw_rate_parameter != 0.0
        || signbit(basis.yaw_rate_parameter))
        return EXIT_FAILURE;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &pitch_only, 1.0, 4.0, &basis
        ) != BBTC_STATUS_SUCCESS
        || basis.spin_rate_parameter != 0.0
        || signbit(basis.spin_rate_parameter)
        || basis.pitch_rate_parameter != 1.0
        || basis.yaw_rate_parameter != 0.0
        || signbit(basis.yaw_rate_parameter))
        return EXIT_FAILURE;

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &yaw_only, 1.0, 4.0, &basis
        ) != BBTC_STATUS_SUCCESS
        || basis.spin_rate_parameter != 0.0
        || signbit(basis.spin_rate_parameter)
        || basis.pitch_rate_parameter != 0.0
        || signbit(basis.pitch_rate_parameter)
        || basis.yaw_rate_parameter != 1.0)
        return EXIT_FAILURE;

    /* Pure evaluation must repeat exactly field by field. */
    bbtc_eb_dimensionless_body_rates_double_t repeated = {0};
    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega, 2.0, 4.0, &repeated
        ) != BBTC_STATUS_SUCCESS
        || repeated.spin_rate_parameter != original.spin_rate_parameter
        || repeated.pitch_rate_parameter != original.pitch_rate_parameter
        || repeated.yaw_rate_parameter != original.yaw_rate_parameter)
        return EXIT_FAILURE;

    return omega.x == 3.0 && omega.y == -5.0 && omega.z == 7.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Exercise native-float range recovery and true final range limits.
 */
static int
test_range_safety_float(void)
{
    bbtc_eb_dimensionless_body_rates_float_t result = {0};

    const int k_overflow = FLT_MAX_EXP / 2;
    const float large = scalbnf(1.0f, k_overflow);
    const bbtc_eb_vec3_float_t omega_large =
    {
        .x = large
    };
    const float expected_large = scalbnf(1.0f, k_overflow - 1);

    if (bbtc_eb_dimensionless_body_rates_evaluate_float(
            &omega_large,
            large,
            large,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != expected_large)
    {
        return EXIT_FAILURE;
    }

    const float near_top = scalbnf(0.75f, FLT_MAX_EXP);
    const bbtc_eb_vec3_float_t omega_near_top =
    {
        .x = near_top
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_float(
            &omega_near_top,
            2.0f,
            near_top,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != 1.0f)
    {
        return EXIT_FAILURE;
    }

    /*
     * A blindly precomputed d/(2V) scale overflows here, while the complete
     * expression remains the finite representable value d/2.
     */
    const bbtc_eb_vec3_float_t omega_ratio_overflow = {.x = FLT_MIN};

    if (bbtc_eb_dimensionless_body_rates_evaluate_float(
            &omega_ratio_overflow, FLT_MAX, FLT_MIN, &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != FLT_MAX / 2.0f)
        return EXIT_FAILURE;

    const int k_underflow = (3 * FLT_MAX_EXP) / 4;
    const float large_rate = scalbnf(1.0f, k_underflow);
    const float tiny_diameter = scalbnf(1.0f, -k_underflow);
    const bbtc_eb_vec3_float_t omega_recovery =
    {
        .x = large_rate
    };
    const float expected_recovery = scalbnf(1.0f, -k_underflow - 1);

    if (bbtc_eb_dimensionless_body_rates_evaluate_float(
            &omega_recovery,
            tiny_diameter,
            large_rate,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != expected_recovery
        || !(result.spin_rate_parameter > 0.0f))
    {
        return EXIT_FAILURE;
    }

    const float min_normal = scalbnf(1.0f, FLT_MIN_EXP - 1);
    const bbtc_eb_vec3_float_t omega_tiny =
    {
        .x = min_normal
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_float(
            &omega_tiny,
            min_normal,
            1.0f,
            &result
        ) != BBTC_STATUS_SUCCESS
        || !result_is_zero_float(&result))
    {
        return EXIT_FAILURE;
    }

    const float overflow_rate = scalbnf(1.0f, FLT_MAX_EXP - 2);
    const bbtc_eb_vec3_float_t omega_overflow =
    {
        .x = overflow_rate
    };

    return bbtc_eb_dimensionless_body_rates_evaluate_float(
               &omega_overflow,
               4.0f,
               0.5f,
               &result
           ) == BBTC_STATUS_NUMERICAL_FAILURE
            && result_is_zero_float(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/** @brief Repeat the representability matrix in native double. */
static int
test_range_safety_double(void)
{
    bbtc_eb_dimensionless_body_rates_double_t result = {0};

    const int k_overflow = DBL_MAX_EXP / 2;
    const double large = scalbn(1.0, k_overflow);
    const bbtc_eb_vec3_double_t omega_large =
    {
        .x = large
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega_large,
            large,
            large,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != scalbn(1.0, k_overflow - 1))
    {
        return EXIT_FAILURE;
    }

    const double near_top = scalbn(0.75, DBL_MAX_EXP);
    const bbtc_eb_vec3_double_t omega_near_top =
    {
        .x = near_top
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega_near_top,
            2.0,
            near_top,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != 1.0)
    {
        return EXIT_FAILURE;
    }

    /*
     * A blindly precomputed d/(2V) scale overflows here, while the complete
     * expression remains the finite representable value d/2.
     */
    const bbtc_eb_vec3_double_t omega_ratio_overflow = {.x = DBL_MIN};

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega_ratio_overflow, DBL_MAX, DBL_MIN, &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != DBL_MAX / 2.0)
        return EXIT_FAILURE;

    const int k_underflow = (3 * DBL_MAX_EXP) / 4;
    const double large_rate = scalbn(1.0, k_underflow);
    const double tiny_diameter = scalbn(1.0, -k_underflow);
    const bbtc_eb_vec3_double_t omega_recovery =
    {
        .x = large_rate
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega_recovery,
            tiny_diameter,
            large_rate,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != scalbn(1.0, -k_underflow - 1)
        || !(result.spin_rate_parameter > 0.0))
    {
        return EXIT_FAILURE;
    }

    const double min_normal = scalbn(1.0, DBL_MIN_EXP - 1);
    const bbtc_eb_vec3_double_t omega_tiny =
    {
        .x = min_normal
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_double(
            &omega_tiny,
            min_normal,
            1.0,
            &result
        ) != BBTC_STATUS_SUCCESS
        || !result_is_zero_double(&result))
    {
        return EXIT_FAILURE;
    }

    const double overflow_rate = scalbn(1.0, DBL_MAX_EXP - 2);
    const bbtc_eb_vec3_double_t omega_overflow =
    {
        .x = overflow_rate
    };

    return bbtc_eb_dimensionless_body_rates_evaluate_double(
               &omega_overflow,
               4.0,
               0.5,
               &result
           ) == BBTC_STATUS_NUMERICAL_FAILURE
            && result_is_zero_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/** @brief Repeat the representability matrix in native long double. */
static int
test_range_safety_long_double(void)
{
    bbtc_eb_dimensionless_body_rates_long_double_t result = {0};

    const int k_overflow = LDBL_MAX_EXP / 2;
    const long double large = scalbnl(1.0L, k_overflow);
    const bbtc_eb_vec3_long_double_t omega_large =
    {
        .x = large
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_long_double(
            &omega_large,
            large,
            large,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != scalbnl(1.0L, k_overflow - 1))
    {
        return EXIT_FAILURE;
    }

    const long double near_top = scalbnl(0.75L, LDBL_MAX_EXP);
    const bbtc_eb_vec3_long_double_t omega_near_top =
    {
        .x = near_top
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_long_double(
            &omega_near_top,
            2.0L,
            near_top,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != 1.0L)
    {
        return EXIT_FAILURE;
    }

    /*
     * A blindly precomputed d/(2V) scale overflows here, while the complete
     * expression remains the finite representable value d/2.
     */
    const bbtc_eb_vec3_long_double_t omega_ratio_overflow = {.x = LDBL_MIN};

    if (bbtc_eb_dimensionless_body_rates_evaluate_long_double(
            &omega_ratio_overflow, LDBL_MAX, LDBL_MIN, &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != LDBL_MAX / 2.0L)
        return EXIT_FAILURE;

    const int k_underflow = (3 * LDBL_MAX_EXP) / 4;
    const long double large_rate = scalbnl(1.0L, k_underflow);
    const long double tiny_diameter = scalbnl(1.0L, -k_underflow);
    const bbtc_eb_vec3_long_double_t omega_recovery =
    {
        .x = large_rate
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_long_double(
            &omega_recovery,
            tiny_diameter,
            large_rate,
            &result
        ) != BBTC_STATUS_SUCCESS
        || result.spin_rate_parameter != scalbnl(1.0L, -k_underflow - 1)
        || !(result.spin_rate_parameter > 0.0L))
    {
        return EXIT_FAILURE;
    }

    const long double min_normal = scalbnl(1.0L, LDBL_MIN_EXP - 1);
    const bbtc_eb_vec3_long_double_t omega_tiny =
    {
        .x = min_normal
    };

    if (bbtc_eb_dimensionless_body_rates_evaluate_long_double(
            &omega_tiny,
            min_normal,
            1.0L,
            &result
        ) != BBTC_STATUS_SUCCESS
        || !result_is_zero_long_double(&result))
    {
        return EXIT_FAILURE;
    }

    const long double overflow_rate = scalbnl(1.0L, LDBL_MAX_EXP - 2);
    const bbtc_eb_vec3_long_double_t omega_overflow =
    {
        .x = overflow_rate
    };

    return bbtc_eb_dimensionless_body_rates_evaluate_long_double(
               &omega_overflow,
               4.0L,
               0.5L,
               &result
           ) == BBTC_STATUS_NUMERICAL_FAILURE
            && result_is_zero_long_double(&result)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Exercise true subnormal inputs when the implementation preserves them.
 *
 * `nextafter*(0, 1)` obtains the smallest positive representable value. If it
 * lies below the family's minimum normal value, the implementation exposes a
 * subnormal input that EB4.1 must accept as finite and nonzero. Choosing
 * `omega = tiny`, `d = 2`, and `V = tiny` gives the exact result one.
 */
static int
test_supported_subnormal_inputs(void)
{
    const float tiny_f = nextafterf(0.0f, 1.0f);
    if (tiny_f > 0.0f && tiny_f < FLT_MIN)
    {
        const bbtc_eb_vec3_float_t omega = {.x = tiny_f};
        bbtc_eb_dimensionless_body_rates_float_t result = {0};
        if (bbtc_eb_dimensionless_body_rates_evaluate_float(
                &omega, 2.0f, tiny_f, &result
            ) != BBTC_STATUS_SUCCESS
            || result.spin_rate_parameter != 1.0f)
            return EXIT_FAILURE;
    }

    const double tiny_d = nextafter(0.0, 1.0);
    if (tiny_d > 0.0 && tiny_d < DBL_MIN)
    {
        const bbtc_eb_vec3_double_t omega = {.x = tiny_d};
        bbtc_eb_dimensionless_body_rates_double_t result = {0};
        if (bbtc_eb_dimensionless_body_rates_evaluate_double(
                &omega, 2.0, tiny_d, &result
            ) != BBTC_STATUS_SUCCESS
            || result.spin_rate_parameter != 1.0)
            return EXIT_FAILURE;
    }

    const long double tiny_l = nextafterl(0.0L, 1.0L);
    if (tiny_l > 0.0L && tiny_l < LDBL_MIN)
    {
        const bbtc_eb_vec3_long_double_t omega = {.x = tiny_l};
        bbtc_eb_dimensionless_body_rates_long_double_t result = {0};
        if (bbtc_eb_dimensionless_body_rates_evaluate_long_double(
                &omega, 2.0L, tiny_l, &result
            ) != BBTC_STATUS_SUCCESS
            || result.spin_rate_parameter != 1.0L)
            return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


int main(void)
{
    if (test_exact_fixture_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_nonexact_fixture_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_diagnostic_precedence() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_zero_component_canonicalization() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_kinematic_invariants() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_range_safety_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_range_safety_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_range_safety_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_supported_subnormal_inputs();
}
