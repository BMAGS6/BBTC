/**
 * @file
 * @brief Tests the EB2.2 constant-drag force contract.
 *
 * These tests freeze:
 *
 * - native model field types and public function signatures;
 * - constant-C_D model validation;
 * - reference-area and complete relative-air validation;
 * - global NaN-before-infinity diagnostic precedence;
 * - exact-zero transactional output;
 * - direction/sign and exact-zero moment semantics;
 * - zero-coefficient, vacuum/zero-q, and zero-direction behavior;
 * - caller-built EB2.1 zero/nonzero consistency checks;
 * - no exact stored-speed-versus-recomputed-norm dependency;
 * - nonrepresentable caller-built direction norms;
 * - robust three-factor drag-magnitude multiplication; and
 * - native float, double, and long-double independence.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


#define BBTC_EB_ASSERT_CONSTANT_DRAG_MODEL(TYPE, SCALAR)                  \
    static_assert(                                                       \
        _Generic(((TYPE*)0)->drag_coefficient, SCALAR: 1, default: 0)   \
    );                                                                   \
    static_assert(offsetof(TYPE, drag_coefficient) == 0)

BBTC_EB_ASSERT_CONSTANT_DRAG_MODEL(
    bbtc_eb_constant_drag_model_float_t,
    float
);
BBTC_EB_ASSERT_CONSTANT_DRAG_MODEL(
    bbtc_eb_constant_drag_model_double_t,
    double
);
BBTC_EB_ASSERT_CONSTANT_DRAG_MODEL(
    bbtc_eb_constant_drag_model_long_double_t,
    long double
);

#undef BBTC_EB_ASSERT_CONSTANT_DRAG_MODEL


typedef bbtc_status_e
(*constant_drag_validate_float_fn)(
    const bbtc_eb_constant_drag_model_float_t*
);

typedef bbtc_status_e
(*constant_drag_validate_double_fn)(
    const bbtc_eb_constant_drag_model_double_t*
);

typedef bbtc_status_e
(*constant_drag_validate_long_double_fn)(
    const bbtc_eb_constant_drag_model_long_double_t*
);

typedef bbtc_status_e
(*constant_drag_evaluate_float_fn)(
    float,
    const bbtc_eb_constant_drag_model_float_t*,
    const bbtc_eb_relative_air_float_t*,
    bbtc_eb_force_moment_float_t*
);

typedef bbtc_status_e
(*constant_drag_evaluate_double_fn)(
    double,
    const bbtc_eb_constant_drag_model_double_t*,
    const bbtc_eb_relative_air_double_t*,
    bbtc_eb_force_moment_double_t*
);

typedef bbtc_status_e
(*constant_drag_evaluate_long_double_fn)(
    long double,
    const bbtc_eb_constant_drag_model_long_double_t*,
    const bbtc_eb_relative_air_long_double_t*,
    bbtc_eb_force_moment_long_double_t*
);

static_assert(
    _Generic(
        &bbtc_eb_constant_drag_model_validate_float,
        constant_drag_validate_float_fn: 1,
        default: 0
    )
);
static_assert(
    _Generic(
        &bbtc_eb_constant_drag_model_validate_double,
        constant_drag_validate_double_fn: 1,
        default: 0
    )
);
static_assert(
    _Generic(
        &bbtc_eb_constant_drag_model_validate_long_double,
        constant_drag_validate_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_constant_drag_evaluate_float,
        constant_drag_evaluate_float_fn: 1,
        default: 0
    )
);
static_assert(
    _Generic(
        &bbtc_eb_constant_drag_evaluate_double,
        constant_drag_evaluate_double_fn: 1,
        default: 0
    )
);
static_assert(
    _Generic(
        &bbtc_eb_constant_drag_evaluate_long_double,
        constant_drag_evaluate_long_double_fn: 1,
        default: 0
    )
);


#define BBTC_EB_DEFINE_CONSTANT_DRAG_TEST_FAMILY(                         \
    SUFFIX, SCALAR, MODEL_T, RELATIVE_AIR_T, FORCE_MOMENT_T,             \
    VALIDATE_FN, EVALUATE_FN, NEXTAFTER_FN, MAX_VALUE                    \
)                                                                         \
    static int                                                            \
    force_moment_is_exact_zero_##SUFFIX(                                  \
        const FORCE_MOMENT_T* const value                                 \
    )                                                                     \
    {                                                                     \
        return value->applied_force_reference_n.x == (SCALAR)0           \
            && !signbit(value->applied_force_reference_n.x)              \
            && value->applied_force_reference_n.y == (SCALAR)0           \
            && !signbit(value->applied_force_reference_n.y)              \
            && value->applied_force_reference_n.z == (SCALAR)0           \
            && !signbit(value->applied_force_reference_n.z)              \
            && value->applied_moment_body_n_m.x == (SCALAR)0             \
            && !signbit(value->applied_moment_body_n_m.x)                \
            && value->applied_moment_body_n_m.y == (SCALAR)0             \
            && !signbit(value->applied_moment_body_n_m.y)                \
            && value->applied_moment_body_n_m.z == (SCALAR)0             \
            && !signbit(value->applied_moment_body_n_m.z);               \
    }                                                                     \
                                                                          \
    static RELATIVE_AIR_T                                                 \
    ordinary_relative_air_##SUFFIX(void)                                  \
    {                                                                     \
        return (RELATIVE_AIR_T)                                           \
        {                                                                 \
            .projectile_relative_to_air_velocity_world_m_per_s =          \
            {                                                             \
                .x = (SCALAR)3,                                           \
                .y = (SCALAR)4,                                           \
                .z = (SCALAR)0                                            \
            },                                                            \
            .projectile_relative_to_air_speed_m_per_s = (SCALAR)5,       \
            .mach_number = (SCALAR)1,                                     \
            .dynamic_pressure_pa = (SCALAR)10                             \
        };                                                                \
    }                                                                     \
                                                                          \
    static int                                                            \
    test_constant_drag_validator_##SUFFIX(void)                            \
    {                                                                     \
        MODEL_T model = {.drag_coefficient = (SCALAR)0};                  \
                                                                          \
        if (VALIDATE_FN(NULL) != BBTC_STATUS_INVALID_ARGUMENT)            \
            return EXIT_FAILURE;                                          \
                                                                          \
        model.drag_coefficient = (SCALAR)NAN;                             \
        if (VALIDATE_FN(&model) != BBTC_STATUS_NAN_INPUT)                 \
            return EXIT_FAILURE;                                          \
                                                                          \
        model.drag_coefficient = (SCALAR)INFINITY;                        \
        if (VALIDATE_FN(&model) != BBTC_STATUS_NONFINITE_INPUT)           \
            return EXIT_FAILURE;                                          \
                                                                          \
        model.drag_coefficient = (SCALAR)-1;                              \
        if (VALIDATE_FN(&model) != BBTC_STATUS_OUTSIDE_DOMAIN)            \
            return EXIT_FAILURE;                                          \
                                                                          \
        model.drag_coefficient = (SCALAR)0;                               \
        if (VALIDATE_FN(&model) != BBTC_STATUS_SUCCESS)                   \
            return EXIT_FAILURE;                                          \
                                                                          \
        model.drag_coefficient = (SCALAR)0.5;                             \
        return VALIDATE_FN(&model) == BBTC_STATUS_SUCCESS                 \
            ? EXIT_SUCCESS                                                \
            : EXIT_FAILURE;                                               \
    }                                                                     \
                                                                          \
    static int                                                            \
    test_constant_drag_evaluator_##SUFFIX(void)                            \
    {                                                                     \
        MODEL_T model = {.drag_coefficient = (SCALAR)0.5};                \
        RELATIVE_AIR_T relative_air = ordinary_relative_air_##SUFFIX();   \
        FORCE_MOMENT_T output =                                           \
        {                                                                 \
            .applied_force_reference_n =                                  \
                {(SCALAR)1, (SCALAR)1, (SCALAR)1},                       \
            .applied_moment_body_n_m =                                    \
                {(SCALAR)1, (SCALAR)1, (SCALAR)1}                        \
        };                                                                \
                                                                          \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, NULL                    \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, NULL, &relative_air, &output                   \
            ) != BBTC_STATUS_INVALID_ARGUMENT                             \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        output.applied_force_reference_n.x = (SCALAR)1;                   \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, NULL, &output                         \
            ) != BBTC_STATUS_INVALID_ARGUMENT                             \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS)                                     \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        if (output.applied_force_reference_n.x != (SCALAR)-6             \
            || output.applied_force_reference_n.y != (SCALAR)-8          \
            || output.applied_force_reference_n.z != (SCALAR)0           \
            || output.applied_moment_body_n_m.x != (SCALAR)0             \
            || output.applied_moment_body_n_m.y != (SCALAR)0             \
            || output.applied_moment_body_n_m.z != (SCALAR)0)            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        if (model.drag_coefficient != (SCALAR)0.5                         \
            || relative_air                                               \
                .projectile_relative_to_air_velocity_world_m_per_s.x      \
                != (SCALAR)3                                              \
            || relative_air                                               \
                .projectile_relative_to_air_velocity_world_m_per_s.y      \
                != (SCALAR)4                                              \
            || relative_air.projectile_relative_to_air_speed_m_per_s      \
                != (SCALAR)5                                              \
            || relative_air.dynamic_pressure_pa != (SCALAR)10)           \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = ordinary_relative_air_##SUFFIX();                  \
        relative_air.projectile_relative_to_air_velocity_world_m_per_s.x =\
            (SCALAR)-3;                                                   \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS                                      \
            || output.applied_force_reference_n.x != (SCALAR)6           \
            || output.applied_force_reference_n.y != (SCALAR)-8)         \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = ordinary_relative_air_##SUFFIX();                  \
        model.drag_coefficient = (SCALAR)0;                               \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS                                      \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        model.drag_coefficient = (SCALAR)0.5;                             \
        relative_air.dynamic_pressure_pa = (SCALAR)0;                     \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS                                      \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = (RELATIVE_AIR_T){0};                               \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS                                      \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = ordinary_relative_air_##SUFFIX();                  \
        model.drag_coefficient = (SCALAR)-1;                              \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        model.drag_coefficient = (SCALAR)0.5;                             \
        if (EVALUATE_FN(                                                  \
                (SCALAR)0, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        if (EVALUATE_FN(                                                  \
                (SCALAR)-1, &model, &relative_air, &output                \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        model.drag_coefficient = (SCALAR)INFINITY;                        \
        relative_air.dynamic_pressure_pa = (SCALAR)NAN;                   \
        if (EVALUATE_FN(                                                  \
                (SCALAR)INFINITY, &model, &relative_air, &output          \
            ) != BBTC_STATUS_NAN_INPUT                                    \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = ordinary_relative_air_##SUFFIX();                  \
        relative_air.mach_number = (SCALAR)NAN;                           \
        if (EVALUATE_FN(                                                  \
                (SCALAR)INFINITY, &model, &relative_air, &output          \
            ) != BBTC_STATUS_NAN_INPUT                                    \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = ordinary_relative_air_##SUFFIX();                  \
        model.drag_coefficient = (SCALAR)0.5;                             \
        if (EVALUATE_FN(                                                  \
                (SCALAR)INFINITY, &model, &relative_air, &output          \
            ) != BBTC_STATUS_NONFINITE_INPUT                              \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        model.drag_coefficient = (SCALAR)0;                               \
        relative_air.projectile_relative_to_air_speed_m_per_s =           \
            (SCALAR)-1;                                                   \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        model.drag_coefficient = (SCALAR)0.5;                             \
        relative_air = ordinary_relative_air_##SUFFIX();                  \
        relative_air.projectile_relative_to_air_speed_m_per_s =           \
            (SCALAR)0;                                                    \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = (RELATIVE_AIR_T){0};                               \
        relative_air.projectile_relative_to_air_speed_m_per_s =           \
            (SCALAR)1;                                                    \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = (RELATIVE_AIR_T){0};                               \
        relative_air.mach_number = (SCALAR)1;                             \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = (RELATIVE_AIR_T){0};                               \
        relative_air.dynamic_pressure_pa = (SCALAR)1;                     \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = (RELATIVE_AIR_T)                                   \
        {                                                                 \
            .projectile_relative_to_air_velocity_world_m_per_s =          \
                {(SCALAR)(MAX_VALUE), (SCALAR)(MAX_VALUE), (SCALAR)0},   \
            .projectile_relative_to_air_speed_m_per_s =                   \
                (SCALAR)(MAX_VALUE),                                      \
            .mach_number = (SCALAR)0,                                     \
            .dynamic_pressure_pa = (SCALAR)0                              \
        };                                                                \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = ordinary_relative_air_##SUFFIX();                  \
        relative_air.projectile_relative_to_air_speed_m_per_s =           \
            (SCALAR)6;                                                    \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS                                      \
            || output.applied_force_reference_n.x != (SCALAR)-6          \
            || output.applied_force_reference_n.y != (SCALAR)-8)         \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air = (RELATIVE_AIR_T)                                   \
        {                                                                 \
            .projectile_relative_to_air_velocity_world_m_per_s =          \
                {(SCALAR)1, (SCALAR)0, (SCALAR)0},                       \
            .projectile_relative_to_air_speed_m_per_s = (SCALAR)1,       \
            .mach_number = (SCALAR)1,                                     \
            .dynamic_pressure_pa = (SCALAR)(MAX_VALUE) / (SCALAR)2       \
        };                                                                \
        model.drag_coefficient = (SCALAR)0.25;                            \
        if (EVALUATE_FN(                                                  \
                (SCALAR)4, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS                                      \
            || output.applied_force_reference_n.x                         \
                != -((SCALAR)(MAX_VALUE) / (SCALAR)2))                   \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        const SCALAR true_minimum =                                       \
            NEXTAFTER_FN((SCALAR)0, (SCALAR)1);                           \
        relative_air.dynamic_pressure_pa = true_minimum;                  \
        model.drag_coefficient = (SCALAR)0.5;                             \
        if (EVALUATE_FN(                                                  \
                (SCALAR)2, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS                                      \
            || output.applied_force_reference_n.x != -true_minimum)      \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        if (EVALUATE_FN(                                                  \
                (SCALAR)1, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_SUCCESS                                      \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        relative_air.dynamic_pressure_pa = (SCALAR)(MAX_VALUE);          \
        model.drag_coefficient = (SCALAR)2;                               \
        if (EVALUATE_FN(                                                  \
                (SCALAR)1, &model, &relative_air, &output                 \
            ) != BBTC_STATUS_NUMERICAL_FAILURE                            \
            || !force_moment_is_exact_zero_##SUFFIX(&output))            \
        {                                                                 \
            return EXIT_FAILURE;                                          \
        }                                                                 \
                                                                          \
        return EXIT_SUCCESS;                                              \
    }

BBTC_EB_DEFINE_CONSTANT_DRAG_TEST_FAMILY(
    float,
    float,
    bbtc_eb_constant_drag_model_float_t,
    bbtc_eb_relative_air_float_t,
    bbtc_eb_force_moment_float_t,
    bbtc_eb_constant_drag_model_validate_float,
    bbtc_eb_constant_drag_evaluate_float,
    nextafterf,
    FLT_MAX
)

BBTC_EB_DEFINE_CONSTANT_DRAG_TEST_FAMILY(
    double,
    double,
    bbtc_eb_constant_drag_model_double_t,
    bbtc_eb_relative_air_double_t,
    bbtc_eb_force_moment_double_t,
    bbtc_eb_constant_drag_model_validate_double,
    bbtc_eb_constant_drag_evaluate_double,
    nextafter,
    DBL_MAX
)

BBTC_EB_DEFINE_CONSTANT_DRAG_TEST_FAMILY(
    long_double,
    long double,
    bbtc_eb_constant_drag_model_long_double_t,
    bbtc_eb_relative_air_long_double_t,
    bbtc_eb_force_moment_long_double_t,
    bbtc_eb_constant_drag_model_validate_long_double,
    bbtc_eb_constant_drag_evaluate_long_double,
    nextafterl,
    LDBL_MAX
)

#undef BBTC_EB_DEFINE_CONSTANT_DRAG_TEST_FAMILY


int
main(void)
{
    if (test_constant_drag_validator_float() != EXIT_SUCCESS
        || test_constant_drag_validator_double() != EXIT_SUCCESS
        || test_constant_drag_validator_long_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (test_constant_drag_evaluator_float() != EXIT_SUCCESS
        || test_constant_drag_evaluator_double() != EXIT_SUCCESS
        || test_constant_drag_evaluator_long_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
