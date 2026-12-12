/**
 * @file
 * @brief Contract tests for EB4.4 ordered binary coefficient composition.
 *
 * Coverage includes native-family addition, applicability OR, structural
 * precedence, callback ordering and failures, cancellation to positive zero,
 * overflow, repeated providers, nested composition, provider binding, and the
 * intended EB3-basic + EB4.3-damping composition path.
 */

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>

#include <bbtc/bbtc.h>


#define BBTC_TEST_DEFINE_COMPOSITION_FAMILY(                                                                 \
    SUFFIX, SCALAR, MAX_VALUE, ANGLES_T, RATES_T, RESULT_T, PROVIDER_T, COMPOSITION_T,                       \
    VALIDATE_FN, EVALUATE_FN, BIND_FN, DISPATCH_FN                                                           \
)                                                                                                            \
    typedef struct test_provider_context_##SUFFIX##_t                                                        \
    {                                                                                                        \
        RESULT_T result;                                                                                     \
        bbtc_status_e status;                                                                                \
        int marker;                                                                                          \
        int* calls;                                                                                          \
        int* order;                                                                                          \
        size_t* order_count;                                                                                 \
    }                                                                                                        \
    test_provider_context_##SUFFIX##_t;                                                                      \
                                                                                                             \
                                                                                                             \
    typedef bbtc_status_e                                                                                    \
    (*validate_##SUFFIX##_fn)(const COMPOSITION_T*);                                                         \
                                                                                                             \
    typedef bbtc_status_e                                                                                    \
    (*evaluate_##SUFFIX##_fn)(                                                                               \
        const COMPOSITION_T*, SCALAR, const ANGLES_T*, const RATES_T*, RESULT_T*                             \
    );                                                                                                       \
                                                                                                             \
    typedef bbtc_status_e                                                                                    \
    (*bind_##SUFFIX##_fn)(const COMPOSITION_T*, PROVIDER_T*);                                                \
                                                                                                             \
    static_assert(_Generic(&VALIDATE_FN, validate_##SUFFIX##_fn: 1, default: 0));                            \
    static_assert(_Generic(&EVALUATE_FN, evaluate_##SUFFIX##_fn: 1, default: 0));                            \
    static_assert(_Generic(&BIND_FN, bind_##SUFFIX##_fn: 1, default: 0));                                    \
    static_assert(                                                                                           \
        offsetof(COMPOSITION_T, first_provider) < offsetof(COMPOSITION_T, second_provider)                   \
    );                                                                                                       \
                                                                                                             \
                                                                                                             \
    static bbtc_status_e                                                                                     \
    callback_##SUFFIX(                                                                                       \
        const void* const context,                                                                           \
        const SCALAR mach_number,                                                                            \
        const ANGLES_T* const angles,                                                                        \
        const RATES_T* const rates,                                                                          \
        RESULT_T* const out_result                                                                           \
    )                                                                                                        \
    {                                                                                                        \
        (void)mach_number;                                                                                   \
        (void)angles;                                                                                        \
        (void)rates;                                                                                         \
                                                                                                             \
        if (context == NULL || out_result == NULL)                                                           \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        const test_provider_context_##SUFFIX##_t* const fixture = context;                                   \
                                                                                                             \
        if (fixture->calls != NULL)                                                                          \
            ++*fixture->calls;                                                                               \
                                                                                                             \
        if (fixture->order != NULL && fixture->order_count != NULL)                                          \
        {                                                                                                    \
            fixture->order[*fixture->order_count] = fixture->marker;                                         \
            ++*fixture->order_count;                                                                         \
        }                                                                                                    \
                                                                                                             \
        *out_result = fixture->result;                                                                       \
        return fixture->status;                                                                              \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static PROVIDER_T                                                                                        \
    make_provider_##SUFFIX(const test_provider_context_##SUFFIX##_t* const context)                          \
    {                                                                                                        \
        return (PROVIDER_T){.evaluate = callback_##SUFFIX, .context = context};                              \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int                                                                                               \
    zero_result_##SUFFIX(const RESULT_T* const result)                                                       \
    {                                                                                                        \
        return result->coefficients.force_x_coefficient      == (SCALAR)0                                    \
            && result->coefficients.force_y_coefficient      == (SCALAR)0                                    \
            && result->coefficients.force_z_coefficient      == (SCALAR)0                                    \
            && result->coefficients.roll_moment_coefficient  == (SCALAR)0                                    \
            && result->coefficients.pitch_moment_coefficient == (SCALAR)0                                    \
            && result->coefficients.yaw_moment_coefficient   == (SCALAR)0                                    \
            && !signbit(result->coefficients.force_x_coefficient)                                            \
            && !signbit(result->coefficients.force_y_coefficient)                                            \
            && !signbit(result->coefficients.force_z_coefficient)                                            \
            && !signbit(result->coefficients.roll_moment_coefficient)                                        \
            && !signbit(result->coefficients.pitch_moment_coefficient)                                       \
            && !signbit(result->coefficients.yaw_moment_coefficient)                                         \
            && result->applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED;                              \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int                                                                                               \
    equal_result_##SUFFIX(const RESULT_T* const a, const RESULT_T* const b)                                  \
    {                                                                                                        \
        return a->coefficients.force_x_coefficient      == b->coefficients.force_x_coefficient               \
            && a->coefficients.force_y_coefficient      == b->coefficients.force_y_coefficient               \
            && a->coefficients.force_z_coefficient      == b->coefficients.force_z_coefficient               \
            && a->coefficients.roll_moment_coefficient  == b->coefficients.roll_moment_coefficient           \
            && a->coefficients.pitch_moment_coefficient == b->coefficients.pitch_moment_coefficient          \
            && a->coefficients.yaw_moment_coefficient   == b->coefficients.yaw_moment_coefficient            \
            && a->applicability_flags                   == b->applicability_flags;                           \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int                                                                                               \
    test_core_##SUFFIX(void)                                                                                 \
    {                                                                                                        \
        int    first_calls  = 0;                                                                             \
        int    second_calls = 0;                                                                             \
        int    order[2]     = {0};                                                                           \
        size_t order_count  = 0;                                                                             \
                                                                                                             \
        const test_provider_context_##SUFFIX##_t first =                                                     \
        {                                                                                                    \
            .result =                                                                                        \
            {                                                                                                \
                .coefficients =                                                                              \
                {                                                                                            \
                    .force_x_coefficient      = (SCALAR)1,                                                   \
                    .force_y_coefficient      = (SCALAR)2,                                                   \
                    .force_z_coefficient      = (SCALAR)3,                                                   \
                    .roll_moment_coefficient  = (SCALAR)4,                                                   \
                    .pitch_moment_coefficient = (SCALAR)5,                                                   \
                    .yaw_moment_coefficient   = (SCALAR)6                                                    \
                },                                                                                           \
                .applicability_flags = BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN                         \
            },                                                                                               \
            .status      = BBTC_STATUS_SUCCESS,                                                              \
            .marker      = 1,                                                                                \
            .calls       = &first_calls,                                                                     \
            .order       = order,                                                                            \
            .order_count = &order_count                                                                      \
        };                                                                                                   \
                                                                                                             \
        const test_provider_context_##SUFFIX##_t second =                                                    \
        {                                                                                                    \
            .result =                                                                                        \
            {                                                                                                \
                .coefficients =                                                                              \
                {                                                                                            \
                    .force_x_coefficient      = (SCALAR)-0.5,                                                \
                    .force_y_coefficient      = (SCALAR)0.25,                                                \
                    .force_z_coefficient      = (SCALAR)-1,                                                  \
                    .roll_moment_coefficient  = (SCALAR)2,                                                   \
                    .pitch_moment_coefficient = (SCALAR)-3,                                                  \
                    .yaw_moment_coefficient   = (SCALAR)4                                                    \
                },                                                                                           \
                .applicability_flags = BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED                    \
            },                                                                                               \
            .status      = BBTC_STATUS_SUCCESS,                                                              \
            .marker      = 2,                                                                                \
            .calls       = &second_calls,                                                                    \
            .order       = order,                                                                            \
            .order_count = &order_count                                                                      \
        };                                                                                                   \
                                                                                                             \
        COMPOSITION_T composition =                                                                          \
        {                                                                                                    \
            .first_provider  = make_provider_##SUFFIX(&first),                                               \
            .second_provider = make_provider_##SUFFIX(&second)                                               \
        };                                                                                                   \
                                                                                                             \
        if (VALIDATE_FN(NULL) != BBTC_STATUS_INVALID_ARGUMENT)                                               \
            return EXIT_FAILURE;                                                                             \
                                                                                                             \
        COMPOSITION_T invalid            = composition;                                                      \
        invalid.second_provider.evaluate = NULL;                                                             \
        const ANGLES_T angles            = {0};                                                              \
        const RATES_T rates              = {0};                                                              \
        RESULT_T result                  = {0};                                                              \
                                                                                                             \
        if (EVALUATE_FN(&invalid, (SCALAR)NAN, &angles, &rates, &result)                                     \
                != BBTC_STATUS_INVALID_ARGUMENT                                                              \
            || first_calls != 0                                                                              \
            || second_calls != 0                                                                             \
            || !zero_result_##SUFFIX(&result))                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        const bbtc_applicability_flags_t flags =                                                             \
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN                                                    \
            | BBTC_APPLICABILITY_ASSUMPTIONS_MATERIALLY_STRESSED;                                            \
                                                                                                             \
        if (EVALUATE_FN(&composition, (SCALAR)1, &angles, &rates, &result)                                   \
                != BBTC_STATUS_SUCCESS                                                                       \
            || first_calls  != 1                                                                             \
            || second_calls != 1                                                                             \
            || order_count  != 2                                                                             \
            || order[0]     != 1                                                                             \
            || order[1]     != 2                                                                             \
            || result.coefficients.force_x_coefficient != (SCALAR)0.5                                        \
            || result.coefficients.force_y_coefficient != (SCALAR)2.25                                       \
            || result.coefficients.force_z_coefficient != (SCALAR)2                                          \
            || result.coefficients.roll_moment_coefficient != (SCALAR)6                                      \
            || result.coefficients.pitch_moment_coefficient != (SCALAR)2                                     \
            || result.coefficients.yaw_moment_coefficient != (SCALAR)10                                      \
            || result.applicability_flags != flags)                                                          \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        first_calls = 0;                                                                                     \
        second_calls = 0;                                                                                    \
        order_count = 0;                                                                                     \
                                                                                                             \
        if (EVALUATE_FN(&composition, (SCALAR)NAN, &angles, &rates, &result)                                 \
                != BBTC_STATUS_NAN_INPUT                                                                     \
            || first_calls  != 0                                                                             \
            || second_calls != 0                                                                             \
            || !zero_result_##SUFFIX(&result))                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        return EXIT_SUCCESS;                                                                                 \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int                                                                                               \
    test_failure_and_range_##SUFFIX(void)                                                                    \
    {                                                                                                        \
        const ANGLES_T angles = {0};                                                                         \
        const RATES_T rates   = {0};                                                                         \
        RESULT_T result       = {0};                                                                         \
        int first_calls       = 0;                                                                           \
        int second_calls      = 0;                                                                           \
                                                                                                             \
        test_provider_context_##SUFFIX##_t first =                                                           \
        {                                                                                                    \
            .result = {.coefficients = {.force_x_coefficient = (SCALAR)9}},                                  \
            .status = BBTC_STATUS_OUTSIDE_DOMAIN,                                                            \
            .calls  = &first_calls                                                                           \
        };                                                                                                   \
        test_provider_context_##SUFFIX##_t second =                                                          \
        {                                                                                                    \
            .status = BBTC_STATUS_SUCCESS,                                                                   \
            .calls  = &second_calls                                                                          \
        };                                                                                                   \
        COMPOSITION_T composition =                                                                          \
        {                                                                                                    \
            .first_provider  = make_provider_##SUFFIX(&first),                                               \
            .second_provider = make_provider_##SUFFIX(&second)                                               \
        };                                                                                                   \
                                                                                                             \
        if (EVALUATE_FN(&composition, (SCALAR)1, &angles, &rates, &result)                                   \
                != BBTC_STATUS_OUTSIDE_DOMAIN                                                                \
            || first_calls  != 1                                                                             \
            || second_calls != 0                                                                             \
            || !zero_result_##SUFFIX(&result))                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        first.status  = BBTC_STATUS_SUCCESS;                                                                 \
        second.status = BBTC_STATUS_NONFINITE_INPUT;                                                         \
        first_calls   = 0;                                                                                   \
        second_calls  = 0;                                                                                   \
                                                                                                             \
        if (EVALUATE_FN(&composition, (SCALAR)1, &angles, &rates, &result)                                   \
                != BBTC_STATUS_NONFINITE_INPUT                                                               \
            || first_calls  != 1                                                                             \
            || second_calls != 1                                                                             \
            || !zero_result_##SUFFIX(&result))                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        first.result =                                                                                       \
            (RESULT_T){.coefficients = {.force_x_coefficient = (SCALAR)(MAX_VALUE)}};                        \
        second.result =                                                                                      \
            (RESULT_T){.coefficients = {.force_x_coefficient = (SCALAR)(MAX_VALUE)}};                        \
        first.status = BBTC_STATUS_SUCCESS;                                                                  \
        second.status = BBTC_STATUS_SUCCESS;                                                                 \
                                                                                                             \
        if (EVALUATE_FN(&composition, (SCALAR)1, &angles, &rates, &result)                                   \
                != BBTC_STATUS_NUMERICAL_FAILURE                                                             \
            || !zero_result_##SUFFIX(&result))                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        first.result =                                                                                       \
            (RESULT_T){.coefficients = {.roll_moment_coefficient = (SCALAR)1}};                              \
        second.result =                                                                                      \
            (RESULT_T){.coefficients = {.roll_moment_coefficient = (SCALAR)-1}};                             \
                                                                                                             \
        if (EVALUATE_FN(&composition, (SCALAR)1, &angles, &rates, &result)                                   \
                != BBTC_STATUS_SUCCESS                                                                       \
            || result.coefficients.roll_moment_coefficient != (SCALAR)0                                      \
            || signbit(result.coefficients.roll_moment_coefficient))                                         \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        return EXIT_SUCCESS;                                                                                 \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int                                                                                               \
    test_repeat_nest_and_bind_##SUFFIX(void)                                                                 \
    {                                                                                                        \
        int calls = 0;                                                                                       \
        const test_provider_context_##SUFFIX##_t repeated_context =                                          \
        {                                                                                                    \
            .result = {.coefficients = {.force_x_coefficient = (SCALAR)0.25}},                               \
            .status = BBTC_STATUS_SUCCESS,                                                                   \
            .calls  = &calls                                                                                 \
        };                                                                                                   \
        const PROVIDER_T repeated = make_provider_##SUFFIX(&repeated_context);                               \
        const COMPOSITION_T repeated_composition =                                                           \
        {                                                                                                    \
            .first_provider  = repeated,                                                                     \
            .second_provider = repeated                                                                      \
        };                                                                                                   \
        const ANGLES_T angles = {0};                                                                         \
        const RATES_T rates   = {0};                                                                         \
        RESULT_T result       = {0};                                                                         \
                                                                                                             \
        if (EVALUATE_FN(                                                                                     \
                &repeated_composition, (SCALAR)1, &angles, &rates, &result                                   \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || calls != 2                                                                                    \
            || result.coefficients.force_x_coefficient != (SCALAR)0.5)                                       \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        int a_calls        = 0;                                                                              \
        int b_calls        = 0;                                                                              \
        int c_calls        = 0;                                                                              \
        int order[3]       = {0};                                                                            \
        size_t order_count = 0;                                                                              \
        const test_provider_context_##SUFFIX##_t a =                                                         \
        {                                                                                                    \
            .result = {.coefficients = {.force_x_coefficient = (SCALAR)1}},                                  \
            .status = BBTC_STATUS_SUCCESS, .marker = 1, .calls = &a_calls,                                   \
            .order = order, .order_count = &order_count                                                      \
        };                                                                                                   \
        const test_provider_context_##SUFFIX##_t b =                                                         \
        {                                                                                                    \
            .result = {.coefficients = {.force_x_coefficient = (SCALAR)2}},                                  \
            .status = BBTC_STATUS_SUCCESS, .marker = 2, .calls = &b_calls,                                   \
            .order  = order, .order_count = &order_count                                                     \
        };                                                                                                   \
        const test_provider_context_##SUFFIX##_t c =                                                         \
        {                                                                                                    \
            .result = {.coefficients = {.force_x_coefficient = (SCALAR)4}},                                  \
            .status = BBTC_STATUS_SUCCESS, .marker = 3, .calls = &c_calls,                                   \
            .order  = order, .order_count = &order_count                                                     \
        };                                                                                                   \
        const COMPOSITION_T inner =                                                                          \
        {                                                                                                    \
            .first_provider  = make_provider_##SUFFIX(&a),                                                   \
            .second_provider = make_provider_##SUFFIX(&b)                                                    \
        };                                                                                                   \
        PROVIDER_T inner_provider = {0};                                                                     \
                                                                                                             \
        if (BIND_FN(&inner, &inner_provider) != BBTC_STATUS_SUCCESS)                                         \
            return EXIT_FAILURE;                                                                             \
                                                                                                             \
        const COMPOSITION_T outer =                                                                          \
        {                                                                                                    \
            .first_provider  = inner_provider,                                                               \
            .second_provider = make_provider_##SUFFIX(&c)                                                    \
        };                                                                                                   \
        PROVIDER_T outer_provider = {0};                                                                     \
                                                                                                             \
        if (BIND_FN(&outer, &outer_provider) != BBTC_STATUS_SUCCESS                                          \
            || outer_provider.context != &outer)                                                             \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        RESULT_T direct     = {0};                                                                           \
        RESULT_T dispatched = {0};                                                                           \
                                                                                                             \
        if (EVALUATE_FN(&outer, (SCALAR)1, &angles, &rates, &direct)                                         \
                != BBTC_STATUS_SUCCESS                                                                       \
            || direct.coefficients.force_x_coefficient != (SCALAR)7)                                         \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        order_count = 0;                                                                                     \
        a_calls     = 0;                                                                                     \
        b_calls     = 0;                                                                                     \
        c_calls     = 0;                                                                                     \
                                                                                                             \
        if (DISPATCH_FN(&outer_provider, (SCALAR)1, &angles, &rates, &dispatched)                            \
                != BBTC_STATUS_SUCCESS                                                                       \
            || !equal_result_##SUFFIX(&direct, &dispatched)                                                  \
            || a_calls     != 1                                                                              \
            || b_calls     != 1                                                                              \
            || c_calls     != 1                                                                              \
            || order_count != 3                                                                              \
            || order[0]    != 1                                                                              \
            || order[1]    != 2                                                                              \
            || order[2]    != 3)                                                                             \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        return EXIT_SUCCESS;                                                                                 \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int                                                                                               \
    test_family_##SUFFIX(void)                                                                               \
    {                                                                                                        \
        if (test_core_##SUFFIX() != EXIT_SUCCESS)                                                            \
            return EXIT_FAILURE;                                                                             \
        if (test_failure_and_range_##SUFFIX() != EXIT_SUCCESS)                                               \
            return EXIT_FAILURE;                                                                             \
        return test_repeat_nest_and_bind_##SUFFIX();                                                         \
    }


BBTC_TEST_DEFINE_COMPOSITION_FAMILY(
    float,
    float,
    FLT_MAX,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_float,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_float,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_float,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_float
)

BBTC_TEST_DEFINE_COMPOSITION_FAMILY(
    double,
    double,
    DBL_MAX,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_double
)

BBTC_TEST_DEFINE_COMPOSITION_FAMILY(
    long_double,
    long double,
    LDBL_MAX,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_long_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_long_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_long_double,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_long_double
)

#undef BBTC_TEST_DEFINE_COMPOSITION_FAMILY


static int
test_static_plus_damping_double(void)
{
    const bbtc_eb_basic_aerodynamic_model_double_t basic_model =
    {
        .zero_incidence_axial_force_coefficient         = -0.25,
        .backward_minus_forward_axial_force_coefficient =  0.5,
        .transverse_force_slope_per_rad                 =  1.0,
        .transverse_moment_slope_per_rad                = -1.0,
        .minimum_calibrated_mach                        =  0.0,
        .maximum_calibrated_mach                        =  5.0,
        .maximum_calibrated_incidence_rad               =  2.0
    };

    bbtc_eb_aerodynamic_coefficient_provider_double_t legacy_provider = {0};

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &basic_model,
            &legacy_provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t
        static_provider = {0};

    if (bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_double(
            &legacy_provider,
            &static_provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_baseline_rotational_damping_model_double_t damping_model =
    {
        .roll_damping_derivative                          = -2.0,
        .pitch_damping_derivative                         = -3.0,
        .yaw_damping_derivative                           = -4.0,
        .minimum_calibrated_mach                          =  0.0,
        .maximum_calibrated_mach                          =  5.0,
        .maximum_calibrated_incidence_rad                 =  2.0,
        .maximum_calibrated_absolute_spin_rate_parameter  =  2.0,
        .maximum_calibrated_absolute_pitch_rate_parameter =  2.0,
        .maximum_calibrated_absolute_yaw_rate_parameter   =  2.0
    };

    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t
        damping_provider = {0};

    if (bbtc_eb_baseline_rotational_damping_model_provider_bind_double(
            &damping_model,
            &damping_provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t
        composition =
        {
            .first_provider  = static_provider,
            .second_provider = damping_provider
        };

    const bbtc_eb_aerodynamic_angles_double_t angles = {0};
    const bbtc_eb_dimensionless_body_rates_double_t rates =
    {
        .spin_rate_parameter  =  0.25,
        .pitch_rate_parameter = -0.5,
        .yaw_rate_parameter   =  0.125
    };
    bbtc_eb_aerodynamic_coefficient_result_double_t result = {0};

    if (bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_double(
            &composition,
            1.0,
            &angles,
            &rates,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result.coefficients.force_x_coefficient          == -0.25
            && result.coefficients.force_y_coefficient      ==  0.0
            && result.coefficients.force_z_coefficient      ==  0.0
            && result.coefficients.roll_moment_coefficient  == -0.5
            && result.coefficients.pitch_moment_coefficient ==  1.5
            && result.coefficients.yaw_moment_coefficient   == -0.5
            && result.applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


int main(void)
{
    if (test_family_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_family_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_family_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_static_plus_damping_double();
}
