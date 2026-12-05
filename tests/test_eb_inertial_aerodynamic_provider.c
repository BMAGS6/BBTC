/**
 * @file
 * @brief Adversarial tests for EB3.5 full inertial aerodynamic composition.
 *
 * The test intentionally treats composition as more than a happy-path wiring
 * exercise. It verifies:
 *
 * - exact public function signatures and record declaration order;
 * - configuration validation without callback invocation;
 * - B2-before-configuration validation precedence;
 * - B7-before-B5 sampling order and exactly-once sampling;
 * - non-inertial B7 rejection before B5;
 * - B7, B5, EB2.1, EB3.2, and coefficient-provider failure propagation;
 * - zero-speed and zero-density structural fast paths;
 * - preservation of constant force and gravity on the zero-speed path;
 * - represented q == 0 underflow with positive density and positive speed
 *   continuing through coefficient evaluation;
 * - preservation of applicability metadata in that underflow case;
 * - componentwise B8 composition overflow classification;
 * - direct-result transactionality;
 * - B10 binding, derivative equality, and intentional metadata discard; and
 * - native float, double, and long-double independence.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>


/*****************************************************************************/
/* Exact public signature checks                                              */
/*****************************************************************************/

typedef bbtc_status_e
(*config_validate_float_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_float_t*
);

typedef bbtc_status_e
(*config_validate_double_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_double_t*
);

typedef bbtc_status_e
(*config_validate_long_double_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_long_double_t*
);

typedef bbtc_status_e
(*evaluate_float_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_float_t*,
    const bbtc_eb_rigid_body_state_float_t*,
    bbtc_eb_inertial_aerodynamic_result_float_t*
);

typedef bbtc_status_e
(*evaluate_double_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_double_t*,
    const bbtc_eb_rigid_body_state_double_t*,
    bbtc_eb_inertial_aerodynamic_result_double_t*
);

typedef bbtc_status_e
(*evaluate_long_double_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_long_double_t*,
    const bbtc_eb_rigid_body_state_long_double_t*,
    bbtc_eb_inertial_aerodynamic_result_long_double_t*
);

typedef bbtc_status_e
(*bind_float_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_float_t*,
    bbtc_eb_state_derivative_provider_float_t*
);

typedef bbtc_status_e
(*bind_double_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_double_t*,
    bbtc_eb_state_derivative_provider_double_t*
);

typedef bbtc_status_e
(*bind_long_double_fn)(
    const bbtc_eb_inertial_aerodynamic_provider_config_long_double_t*,
    bbtc_eb_state_derivative_provider_long_double_t*
);


static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_provider_config_validate_float,
        config_validate_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_provider_config_validate_double,
        config_validate_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_provider_config_validate_long_double,
        config_validate_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_evaluate_float,
        evaluate_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_evaluate_double,
        evaluate_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_evaluate_long_double,
        evaluate_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_provider_bind_float,
        bind_float_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_provider_bind_double,
        bind_double_fn: 1,
        default: 0
    )
);

static_assert(
    _Generic(
        &bbtc_eb_inertial_aerodynamic_provider_bind_long_double,
        bind_long_double_fn: 1,
        default: 0
    )
);

static_assert(
    offsetof(
        bbtc_eb_inertial_aerodynamic_provider_config_double_t,
        projectile
    )
    < offsetof(
        bbtc_eb_inertial_aerodynamic_provider_config_double_t,
        constant_force_moment
    )
);

static_assert(
    offsetof(
        bbtc_eb_inertial_aerodynamic_provider_config_double_t,
        constant_force_moment
    )
    < offsetof(
        bbtc_eb_inertial_aerodynamic_provider_config_double_t,
        reference_frame_provider
    )
);

static_assert(
    offsetof(
        bbtc_eb_inertial_aerodynamic_provider_config_double_t,
        reference_frame_provider
    )
    < offsetof(
        bbtc_eb_inertial_aerodynamic_provider_config_double_t,
        environment_provider
    )
);

static_assert(
    offsetof(
        bbtc_eb_inertial_aerodynamic_provider_config_double_t,
        environment_provider
    )
    < offsetof(
        bbtc_eb_inertial_aerodynamic_provider_config_double_t,
        aerodynamic_coefficient_provider
    )
);

static_assert(
    offsetof(
        bbtc_eb_inertial_aerodynamic_result_double_t,
        derivative
    )
    < offsetof(
        bbtc_eb_inertial_aerodynamic_result_double_t,
        applicability_flags
    )
);


/*****************************************************************************/
/* Test controls and call-order observations                                  */
/*****************************************************************************/

typedef enum test_mode_e
{
    TEST_MODE_ORDINARY = 0,
    TEST_MODE_REFERENCE_FAILURE = 1,
    TEST_MODE_NONINERTIAL_REFERENCE = 2,
    TEST_MODE_ENVIRONMENT_FAILURE = 3,
    TEST_MODE_COEFFICIENT_FAILURE = 4,
    TEST_MODE_ZERO_SPEED = 5,
    TEST_MODE_VACUUM = 6,
    TEST_MODE_PURE_LATERAL = 7,
    TEST_MODE_DYNAMIC_PRESSURE_UNDERFLOW = 8,
    TEST_MODE_RELATIVE_AIR_OVERFLOW = 9,
    TEST_MODE_COMPOSITION_OVERFLOW = 10
}
test_mode_e;


typedef struct test_control_t
{
    test_mode_e mode;
}
test_control_t;


typedef struct test_observation_t
{
    unsigned int sequence;
    unsigned int reference_calls;
    unsigned int environment_calls;
    unsigned int coefficient_calls;
    unsigned int reference_order;
    unsigned int environment_order;
    unsigned int coefficient_order;
}
test_observation_t;


/*
 * Mutable observations are deliberately test-global rather than provider
 * context. Production provider context remains semantically immutable.
 */
static test_observation_t observation = {0};


static void
reset_observation(void)
{
    observation = (test_observation_t){0};
}


/*****************************************************************************/
/* Native provider fixtures                                                   */
/*****************************************************************************/

#define BBTC_TEST_DEFINE_PROVIDERS(SUFFIX, SCALAR, TRUE_MIN, MAX_VALUE)        \
    static bbtc_status_e                                                       \
    test_reference_provider_##SUFFIX(                                          \
        const void* const context,                                             \
        const bbtc_eb_vec3_##SUFFIX##_t* const position,                      \
        const SCALAR time_s,                                                   \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t* const out_sample         \
    )                                                                          \
    {                                                                          \
        (void)position;                                                        \
        (void)time_s;                                                          \
                                                                               \
        const test_control_t* const control = context;                         \
                                                                               \
        ++observation.reference_calls;                                         \
        observation.reference_order = ++observation.sequence;                 \
                                                                               \
        if (control == NULL)                                                   \
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                     \
                                                                               \
        *out_sample =                                                          \
            (bbtc_eb_reference_frame_sample_##SUFFIX##_t){0};                 \
                                                                               \
        if (control->mode == TEST_MODE_REFERENCE_FAILURE)                     \
            return BBTC_STATUS_ITERATION_LIMIT;                               \
                                                                               \
        if (control->mode == TEST_MODE_NONINERTIAL_REFERENCE)                 \
        {                                                                      \
            out_sample                                                         \
                ->reference_frame_angular_velocity_reference_rad_per_s.x =     \
                (SCALAR)1;                                                     \
        }                                                                      \
                                                                               \
        if (control->mode == TEST_MODE_ZERO_SPEED)                            \
        {                                                                      \
            out_sample                                                         \
                ->gravitational_acceleration_reference_m_per_s2.x =            \
                (SCALAR)3;                                                     \
        }                                                                      \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    static bbtc_status_e                                                       \
    test_environment_provider_##SUFFIX(                                        \
        const void* const context,                                             \
        const bbtc_eb_vec3_##SUFFIX##_t* const position,                      \
        const SCALAR time_s,                                                   \
        bbtc_eb_environment_sample_##SUFFIX##_t* const out_sample             \
    )                                                                          \
    {                                                                          \
        (void)position;                                                        \
        (void)time_s;                                                          \
                                                                               \
        const test_control_t* const control = context;                         \
                                                                               \
        ++observation.environment_calls;                                       \
        observation.environment_order = ++observation.sequence;               \
                                                                               \
        if (control == NULL)                                                   \
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                     \
                                                                               \
        *out_sample =                                                          \
            (bbtc_eb_environment_sample_##SUFFIX##_t){0};                     \
                                                                               \
        if (control->mode == TEST_MODE_ENVIRONMENT_FAILURE)                   \
            return BBTC_STATUS_ITERATION_LIMIT;                               \
                                                                               \
        out_sample->temperature_k = (SCALAR)300;                              \
        out_sample->absolute_pressure_pa = (SCALAR)0;                         \
        out_sample->air_density_kg_per_m3 = (SCALAR)1;                        \
        out_sample->speed_of_sound_m_per_s = (SCALAR)1;                       \
                                                                               \
        if (control->mode == TEST_MODE_ZERO_SPEED)                            \
        {                                                                      \
            out_sample->air_velocity_world_m_per_s.x = (SCALAR)1;             \
        }                                                                      \
        else if (control->mode == TEST_MODE_VACUUM)                           \
        {                                                                      \
            out_sample->air_density_kg_per_m3 = (SCALAR)0;                    \
            out_sample->speed_of_sound_m_per_s = (SCALAR)0;                   \
        }                                                                      \
        else if (control->mode == TEST_MODE_DYNAMIC_PRESSURE_UNDERFLOW)       \
        {                                                                      \
            out_sample->air_density_kg_per_m3 = (TRUE_MIN);                   \
            out_sample->speed_of_sound_m_per_s = (SCALAR)1;                   \
        }                                                                      \
        else if (control->mode == TEST_MODE_RELATIVE_AIR_OVERFLOW)            \
        {                                                                      \
            out_sample->air_velocity_world_m_per_s.x = -(MAX_VALUE);          \
        }                                                                      \
        else if (control->mode == TEST_MODE_COMPOSITION_OVERFLOW)             \
        {                                                                      \
            out_sample->air_density_kg_per_m3 = (SCALAR)2;                    \
            out_sample->speed_of_sound_m_per_s = (SCALAR)1;                   \
        }                                                                      \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    static bbtc_status_e                                                       \
    test_coefficient_provider_##SUFFIX(                                        \
        const void* const context,                                             \
        const SCALAR mach_number,                                              \
        const bbtc_eb_aerodynamic_angles_##SUFFIX##_t* const angles,          \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t* const out_result \
    )                                                                          \
    {                                                                          \
        (void)mach_number;                                                     \
        (void)angles;                                                          \
                                                                               \
        const test_control_t* const control = context;                         \
                                                                               \
        ++observation.coefficient_calls;                                       \
        observation.coefficient_order = ++observation.sequence;               \
                                                                               \
        if (control == NULL)                                                   \
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                     \
                                                                               \
        /*                                                                     \
         * Aggregate assignment explicitly initializes every named result     \
         * member before this successful callback returns.                     \
         */                                                                    \
        *out_result =                                                          \
            (bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t){0};         \
                                                                               \
        if (control->mode == TEST_MODE_COEFFICIENT_FAILURE)                   \
            return BBTC_STATUS_ITERATION_LIMIT;                               \
                                                                               \
        if (control->mode == TEST_MODE_COMPOSITION_OVERFLOW)                  \
        {                                                                      \
            out_result->coefficients.force_x_coefficient = (MAX_VALUE);       \
        }                                                                      \
        else                                                                   \
        {                                                                      \
            out_result->coefficients.force_x_coefficient = (SCALAR)-0.5;      \
        }                                                                      \
                                                                               \
        out_result->applicability_flags =                                     \
            BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;                 \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }


BBTC_TEST_DEFINE_PROVIDERS(float, float, FLT_TRUE_MIN, FLT_MAX)
BBTC_TEST_DEFINE_PROVIDERS(double, double, DBL_TRUE_MIN, DBL_MAX)
BBTC_TEST_DEFINE_PROVIDERS(
    long_double,
    long double,
    LDBL_TRUE_MIN,
    LDBL_MAX
)

#undef BBTC_TEST_DEFINE_PROVIDERS


/*****************************************************************************/
/* Native fixtures and result helpers                                         */
/*****************************************************************************/

#define BBTC_TEST_DEFINE_FIXTURES(SUFFIX, SCALAR, MAX_VALUE)                   \
    static bbtc_eb_rigid_body_state_##SUFFIX##_t                              \
    make_state_##SUFFIX(const test_control_t* const control)                   \
    {                                                                          \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state = {0};                    \
                                                                               \
        state.orientation_world_from_body.w = (SCALAR)1;                      \
        state.velocity_m_per_s.x = (SCALAR)1;                                 \
                                                                               \
        if (control->mode == TEST_MODE_PURE_LATERAL)                          \
        {                                                                      \
            state.velocity_m_per_s.x = (SCALAR)0;                             \
            state.velocity_m_per_s.y = (SCALAR)1;                             \
        }                                                                      \
        else if (control->mode == TEST_MODE_RELATIVE_AIR_OVERFLOW)            \
        {                                                                      \
            state.velocity_m_per_s.x = (MAX_VALUE);                           \
        }                                                                      \
                                                                               \
        return state;                                                          \
    }                                                                          \
                                                                               \
                                                                               \
    static bbtc_eb_projectile_properties_##SUFFIX##_t                         \
    make_projectile_##SUFFIX(void)                                             \
    {                                                                          \
        return (bbtc_eb_projectile_properties_##SUFFIX##_t)                   \
        {                                                                      \
            .principal_inertia =                                               \
            {                                                                  \
                .moment_about_x_kg_m2 = (SCALAR)1,                            \
                .moment_about_y_kg_m2 = (SCALAR)1,                            \
                .moment_about_z_kg_m2 = (SCALAR)1                             \
            },                                                                 \
            .mass_kg = (SCALAR)1,                                              \
            .reference_diameter_m = (SCALAR)1,                                \
            .reference_area_m2 = (SCALAR)1                                    \
        };                                                                     \
    }                                                                          \
                                                                               \
                                                                               \
    static bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t          \
    make_config_##SUFFIX(const test_control_t* const control)                  \
    {                                                                          \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t config =    \
            {0};                                                              \
                                                                               \
        /*                                                                     \
         * Establish the entire fixture at exact zero first. This retains the \
         * intended zero constant B8 load while avoiding GCC's                \
         * -Wmissing-braces diagnostic for abbreviated nested aggregates.      \
         *                                                                     \
         * Only the members needed by this fixture are then assigned. This    \
         * is both warning-clean and easier to audit than deeply nested brace  \
         * initialization.                                                     \
         */                                                                    \
        config.projectile = make_projectile_##SUFFIX();                       \
                                                                               \
        config.reference_frame_provider.sample =                              \
            test_reference_provider_##SUFFIX;                                 \
        config.reference_frame_provider.context = control;                    \
                                                                               \
        config.environment_provider.sample =                                  \
            test_environment_provider_##SUFFIX;                               \
        config.environment_provider.context = control;                        \
                                                                               \
        config.aerodynamic_coefficient_provider.evaluate =                    \
            test_coefficient_provider_##SUFFIX;                               \
        config.aerodynamic_coefficient_provider.context = control;            \
                                                                               \
        if (control->mode == TEST_MODE_ZERO_SPEED)                            \
        {                                                                      \
            config.constant_force_moment.applied_force_reference_n.x =        \
                (SCALAR)2;                                                     \
        }                                                                      \
        else if (control->mode == TEST_MODE_COMPOSITION_OVERFLOW)             \
        {                                                                      \
            config.constant_force_moment.applied_force_reference_n.x =        \
                (MAX_VALUE);                                                   \
        }                                                                      \
                                                                               \
        return config;                                                         \
    }                                                                          \
                                                                               \
                                                                               \
    static int                                                                 \
    result_is_exact_zero_##SUFFIX(                                             \
        const bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t* const result \
    )                                                                          \
    {                                                                          \
        const bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const d =     \
            &result->derivative;                                               \
                                                                               \
        return d->orientation_world_from_body_derivative_per_s.x == (SCALAR)0 \
            && d->orientation_world_from_body_derivative_per_s.y == (SCALAR)0 \
            && d->orientation_world_from_body_derivative_per_s.z == (SCALAR)0 \
            && d->orientation_world_from_body_derivative_per_s.w == (SCALAR)0 \
            && d->position_derivative_reference_m_per_s.x == (SCALAR)0        \
            && d->position_derivative_reference_m_per_s.y == (SCALAR)0        \
            && d->position_derivative_reference_m_per_s.z == (SCALAR)0        \
            && d->velocity_derivative_reference_m_per_s2.x == (SCALAR)0       \
            && d->velocity_derivative_reference_m_per_s2.y == (SCALAR)0       \
            && d->velocity_derivative_reference_m_per_s2.z == (SCALAR)0       \
            && d->angular_velocity_derivative_body_rad_per_s2.x == (SCALAR)0  \
            && d->angular_velocity_derivative_body_rad_per_s2.y == (SCALAR)0  \
            && d->angular_velocity_derivative_body_rad_per_s2.z == (SCALAR)0  \
            && !signbit(                                                      \
                d->orientation_world_from_body_derivative_per_s.x             \
            )                                                                  \
            && !signbit(                                                      \
                d->orientation_world_from_body_derivative_per_s.y             \
            )                                                                  \
            && !signbit(                                                      \
                d->orientation_world_from_body_derivative_per_s.z             \
            )                                                                  \
            && !signbit(                                                      \
                d->orientation_world_from_body_derivative_per_s.w             \
            )                                                                  \
            && !signbit(d->position_derivative_reference_m_per_s.x)           \
            && !signbit(d->position_derivative_reference_m_per_s.y)           \
            && !signbit(d->position_derivative_reference_m_per_s.z)           \
            && !signbit(d->velocity_derivative_reference_m_per_s2.x)          \
            && !signbit(d->velocity_derivative_reference_m_per_s2.y)          \
            && !signbit(d->velocity_derivative_reference_m_per_s2.z)          \
            && !signbit(d->angular_velocity_derivative_body_rad_per_s2.x)     \
            && !signbit(d->angular_velocity_derivative_body_rad_per_s2.y)     \
            && !signbit(d->angular_velocity_derivative_body_rad_per_s2.z)     \
            && result->applicability_flags                                    \
                == BBTC_APPLICABILITY_NONE_REPORTED;                          \
    }                                                                          \
                                                                               \
                                                                               \
    static int                                                                 \
    derivative_equal_##SUFFIX(                                                 \
        const bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const a,      \
        const bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const b       \
    )                                                                          \
    {                                                                          \
        return a->orientation_world_from_body_derivative_per_s.x              \
                == b->orientation_world_from_body_derivative_per_s.x          \
            && a->orientation_world_from_body_derivative_per_s.y              \
                == b->orientation_world_from_body_derivative_per_s.y          \
            && a->orientation_world_from_body_derivative_per_s.z              \
                == b->orientation_world_from_body_derivative_per_s.z          \
            && a->orientation_world_from_body_derivative_per_s.w              \
                == b->orientation_world_from_body_derivative_per_s.w          \
            && a->position_derivative_reference_m_per_s.x                     \
                == b->position_derivative_reference_m_per_s.x                 \
            && a->position_derivative_reference_m_per_s.y                     \
                == b->position_derivative_reference_m_per_s.y                 \
            && a->position_derivative_reference_m_per_s.z                     \
                == b->position_derivative_reference_m_per_s.z                 \
            && a->velocity_derivative_reference_m_per_s2.x                    \
                == b->velocity_derivative_reference_m_per_s2.x                \
            && a->velocity_derivative_reference_m_per_s2.y                    \
                == b->velocity_derivative_reference_m_per_s2.y                \
            && a->velocity_derivative_reference_m_per_s2.z                    \
                == b->velocity_derivative_reference_m_per_s2.z                \
            && a->angular_velocity_derivative_body_rad_per_s2.x               \
                == b->angular_velocity_derivative_body_rad_per_s2.x           \
            && a->angular_velocity_derivative_body_rad_per_s2.y               \
                == b->angular_velocity_derivative_body_rad_per_s2.y           \
            && a->angular_velocity_derivative_body_rad_per_s2.z               \
                == b->angular_velocity_derivative_body_rad_per_s2.z;          \
    }


BBTC_TEST_DEFINE_FIXTURES(float, float, FLT_MAX)
BBTC_TEST_DEFINE_FIXTURES(double, double, DBL_MAX)
BBTC_TEST_DEFINE_FIXTURES(long_double, long double, LDBL_MAX)

#undef BBTC_TEST_DEFINE_FIXTURES


/*****************************************************************************/
/* Configuration, entry, and B10 binding validation                           */
/*****************************************************************************/

#define BBTC_TEST_DEFINE_CONFIGURATION_TEST(SUFFIX, SCALAR)                    \
    static int                                                                 \
    test_configuration_and_binding_##SUFFIX(void)                              \
    {                                                                          \
        const test_control_t control =                                         \
        {                                                                      \
            .mode = TEST_MODE_ORDINARY                                         \
        };                                                                     \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t config =    \
            make_config_##SUFFIX(&control);                                    \
                                                                               \
        reset_observation();                                                   \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                NULL                                                           \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                &config                                                        \
            ) != BBTC_STATUS_SUCCESS                                           \
            || observation.reference_calls != 0U                              \
            || observation.environment_calls != 0U                            \
            || observation.coefficient_calls != 0U)                           \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t invalid =   \
            config;                                                            \
        invalid.projectile.mass_kg = (SCALAR)0;                               \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                &invalid                                                       \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN)                                  \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        invalid = config;                                                      \
        invalid.constant_force_moment.applied_force_reference_n.x =           \
            (SCALAR)NAN;                                                       \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                &invalid                                                       \
            ) != BBTC_STATUS_NAN_INPUT)                                       \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        invalid = config;                                                      \
        invalid.reference_frame_provider.sample = NULL;                        \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                &invalid                                                       \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        invalid = config;                                                      \
        invalid.environment_provider.sample = NULL;                            \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                &invalid                                                       \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        invalid = config;                                                      \
        invalid.aerodynamic_coefficient_provider.evaluate = NULL;             \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                &invalid                                                       \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (observation.reference_calls != 0U                                 \
            || observation.environment_calls != 0U                            \
            || observation.coefficient_calls != 0U)                           \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &config,                                                       \
                NULL                                                           \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t provider = {0};        \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &config,                                                       \
                &provider                                                      \
            ) != BBTC_STATUS_SUCCESS                                           \
            || provider.evaluate == NULL                                      \
            || provider.context != &config)                                   \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                NULL,                                                          \
                &provider                                                      \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                 \
            || provider.evaluate != NULL                                      \
            || provider.context != NULL)                                      \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        provider.evaluate = NULL;                                              \
        provider.context = NULL;                                               \
        invalid = config;                                                      \
        invalid.environment_provider.sample = NULL;                            \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &invalid,                                                      \
                &provider                                                      \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                 \
            || provider.evaluate != NULL                                      \
            || provider.context != NULL)                                      \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return observation.reference_calls == 0U                              \
                && observation.environment_calls == 0U                        \
                && observation.coefficient_calls == 0U                        \
            ? EXIT_SUCCESS                                                     \
            : EXIT_FAILURE;                                                    \
    }


BBTC_TEST_DEFINE_CONFIGURATION_TEST(float, float)
BBTC_TEST_DEFINE_CONFIGURATION_TEST(double, double)
BBTC_TEST_DEFINE_CONFIGURATION_TEST(long_double, long double)

#undef BBTC_TEST_DEFINE_CONFIGURATION_TEST


#define BBTC_TEST_DEFINE_ENTRY_VALIDATION_TEST(SUFFIX, SCALAR)                 \
    static int                                                                 \
    test_entry_validation_##SUFFIX(void)                                       \
    {                                                                          \
        const test_control_t control =                                         \
        {                                                                      \
            .mode = TEST_MODE_ORDINARY                                         \
        };                                                                     \
                                                                               \
        const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t       \
            config = make_config_##SUFFIX(&control);                          \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state =                         \
            make_state_##SUFFIX(&control);                                     \
        bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};       \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(                   \
                &config,                                                       \
                &state,                                                        \
                NULL                                                           \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        result.derivative.position_derivative_reference_m_per_s.x =           \
            (SCALAR)123;                                                       \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(                   \
                NULL,                                                          \
                &state,                                                        \
                &result                                                        \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                 \
            || !result_is_exact_zero_##SUFFIX(&result))                       \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        result.derivative.position_derivative_reference_m_per_s.x =           \
            (SCALAR)123;                                                       \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(                   \
                &config,                                                       \
                NULL,                                                          \
                &result                                                        \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                 \
            || !result_is_exact_zero_##SUFFIX(&result))                       \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * State validation precedes configuration validation once both       \
         * required top-level pointers are non-null.                           \
         */                                                                    \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            invalid_config = config;                                           \
        invalid_config.environment_provider.sample = NULL;                     \
        state.time_s = (SCALAR)NAN;                                            \
                                                                               \
        reset_observation();                                                   \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(                   \
                &invalid_config,                                               \
                &state,                                                        \
                &result                                                        \
            ) != BBTC_STATUS_NAN_INPUT                                        \
            || !result_is_exact_zero_##SUFFIX(&result)                        \
            || observation.reference_calls != 0U                              \
            || observation.environment_calls != 0U                            \
            || observation.coefficient_calls != 0U)                           \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_ENTRY_VALIDATION_TEST(float, float)
BBTC_TEST_DEFINE_ENTRY_VALIDATION_TEST(double, double)
BBTC_TEST_DEFINE_ENTRY_VALIDATION_TEST(long_double, long double)

#undef BBTC_TEST_DEFINE_ENTRY_VALIDATION_TEST


/*****************************************************************************/
/* Ordinary full path + B10 equality                                          */
/*****************************************************************************/

#define BBTC_TEST_DEFINE_ORDINARY_PIPELINE_TEST(SUFFIX, SCALAR)                \
    static int                                                                 \
    test_ordinary_pipeline_##SUFFIX(void)                                      \
    {                                                                          \
        const test_control_t control =                                         \
        {                                                                      \
            .mode = TEST_MODE_ORDINARY                                         \
        };                                                                     \
                                                                               \
        const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t       \
            config = make_config_##SUFFIX(&control);                          \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t state =                   \
            make_state_##SUFFIX(&control);                                     \
                                                                               \
        bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t direct = {0};       \
                                                                               \
        reset_observation();                                                   \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(                   \
                &config,                                                       \
                &state,                                                        \
                &direct                                                        \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (observation.reference_calls != 1U                                 \
            || observation.environment_calls != 1U                            \
            || observation.coefficient_calls != 1U                            \
            || observation.reference_order != 1U                              \
            || observation.environment_order != 2U                            \
            || observation.coefficient_order != 3U)                           \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * rho=1, V=1 -> q=0.5. C_X=-0.5 and S=1 therefore produce           \
         * F_X=-0.25 N. Mass is 1 kg and gravity is zero.                     \
         */                                                                    \
        if (direct.derivative.position_derivative_reference_m_per_s.x         \
                != (SCALAR)1                                                  \
            || direct.derivative.velocity_derivative_reference_m_per_s2.x    \
                != (SCALAR)-0.25                                              \
            || direct.applicability_flags                                     \
                != BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED)          \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t provider = {0};        \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &config,                                                       \
                &provider                                                      \
            ) != BBTC_STATUS_SUCCESS                                           \
            || provider.evaluate == NULL                                      \
            || provider.context != &config)                                   \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t via_b10 = {0};      \
                                                                               \
        reset_observation();                                                   \
                                                                               \
        if (bbtc_eb_state_derivative_provider_evaluate_##SUFFIX(              \
                &provider,                                                     \
                &state,                                                        \
                &via_b10                                                       \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (observation.reference_calls != 1U                                 \
            || observation.environment_calls != 1U                            \
            || observation.coefficient_calls != 1U                            \
            || !derivative_equal_##SUFFIX(                                    \
                &direct.derivative,                                            \
                &via_b10                                                       \
            ))                                                                 \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_ORDINARY_PIPELINE_TEST(float, float)
BBTC_TEST_DEFINE_ORDINARY_PIPELINE_TEST(double, double)
BBTC_TEST_DEFINE_ORDINARY_PIPELINE_TEST(long_double, long double)

#undef BBTC_TEST_DEFINE_ORDINARY_PIPELINE_TEST


/*****************************************************************************/
/* Structural-zero, underflow, and failure-order matrix                       */
/*****************************************************************************/

#define BBTC_TEST_DEFINE_EDGE_MATRIX(                                          \
    SUFFIX, SCALAR, TRUE_MIN, MAX_VALUE, RELATIVE_AIR_T, RELATIVE_AIR_EVAL    \
)                                                                              \
    static int                                                                 \
    test_edge_matrix_##SUFFIX(void)                                            \
    {                                                                          \
        /* Exact zero relative speed: skip EB3.1-EB3.4 but keep load/gravity. */\
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_ZERO_SPEED                                   \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_SUCCESS                                      \
                || observation.reference_calls != 1U                          \
                || observation.environment_calls != 1U                        \
                || observation.coefficient_calls != 0U                        \
                || result.applicability_flags                                 \
                    != BBTC_APPLICABILITY_NONE_REPORTED                       \
                || result.derivative.velocity_derivative_reference_m_per_s2.x \
                    != (SCALAR)5)                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /* Exact vacuum with nonzero velocity also bypasses coefficient work. */\
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_VACUUM                                       \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_SUCCESS                                      \
                || observation.coefficient_calls != 0U                        \
                || result.applicability_flags                                 \
                    != BBTC_APPLICABILITY_NONE_REPORTED                       \
                || result.derivative.velocity_derivative_reference_m_per_s2.x \
                    != (SCALAR)0)                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Positive density and positive speed can still yield represented    \
         * q==0 when the mathematically positive value lies below TRUE_MIN.    \
         * That is not a structural-zero case.                                 \
         */                                                                    \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_DYNAMIC_PRESSURE_UNDERFLOW                   \
            };                                                                 \
                                                                               \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_environment_sample_##SUFFIX##_t environment = {0};       \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (test_environment_provider_##SUFFIX(                            \
                    &control,                                                  \
                    &state.position_m,                                         \
                    state.time_s,                                              \
                    &environment                                               \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            RELATIVE_AIR_T relative_air = {0};                                \
                                                                               \
            if (RELATIVE_AIR_EVAL(                                             \
                    &state.velocity_m_per_s,                                   \
                    &environment,                                              \
                    &relative_air                                              \
                ) != BBTC_STATUS_SUCCESS                                      \
                || !(environment.air_density_kg_per_m3 > (SCALAR)0)          \
                || !(relative_air.projectile_relative_to_air_speed_m_per_s    \
                    > (SCALAR)0)                                              \
                || relative_air.dynamic_pressure_pa != (SCALAR)0)             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_SUCCESS                                      \
                || observation.coefficient_calls != 1U                        \
                || result.applicability_flags                                 \
                    != BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED       \
                || result.derivative.velocity_derivative_reference_m_per_s2.x \
                    != (SCALAR)0)                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /* Nonzero pure-lateral flow preserves EB3.2's undefined-alpha error. */\
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_PURE_LATERAL                                 \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_OUTSIDE_DOMAIN                               \
                || observation.reference_calls != 1U                          \
                || observation.environment_calls != 1U                        \
                || observation.coefficient_calls != 0U                        \
                || !result_is_exact_zero_##SUFFIX(&result))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /* Non-inertial B7 sample must stop the pipeline before B5. */         \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_NONINERTIAL_REFERENCE                        \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                  \
                || observation.reference_calls != 1U                          \
                || observation.environment_calls != 0U                        \
                || observation.coefficient_calls != 0U                        \
                || !result_is_exact_zero_##SUFFIX(&result))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /* B7 failure propagates unchanged and suppresses every later stage. */\
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_REFERENCE_FAILURE                            \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_ITERATION_LIMIT                              \
                || observation.reference_calls != 1U                          \
                || observation.environment_calls != 0U                        \
                || observation.coefficient_calls != 0U                        \
                || !result_is_exact_zero_##SUFFIX(&result))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /* B5 failure occurs only after one successful B7 sample. */           \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_ENVIRONMENT_FAILURE                          \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_ITERATION_LIMIT                              \
                || observation.reference_calls != 1U                          \
                || observation.environment_calls != 1U                        \
                || observation.coefficient_calls != 0U                        \
                || !result_is_exact_zero_##SUFFIX(&result))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Both projectile and air velocities are individually finite while   \
         * subtraction overflows inside EB2.1.                                 \
         */                                                                    \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_RELATIVE_AIR_OVERFLOW                        \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_NUMERICAL_FAILURE                            \
                || observation.reference_calls != 1U                          \
                || observation.environment_calls != 1U                        \
                || observation.coefficient_calls != 0U                        \
                || !result_is_exact_zero_##SUFFIX(&result))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /* Coefficient-provider failure propagates after B7, B5, EB2.1-3.2. */\
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_COEFFICIENT_FAILURE                          \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_ITERATION_LIMIT                              \
                || observation.reference_calls != 1U                          \
                || observation.environment_calls != 1U                        \
                || observation.coefficient_calls != 1U                        \
                || !result_is_exact_zero_##SUFFIX(&result))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * q=1, S=1, C_X=MAX gives a finite MAX aerodynamic force. Adding     \
         * the independently valid constant MAX load must overflow only at     \
         * the B8 composition stage. Applicability must not leak on failure.   \
         */                                                                    \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_COMPOSITION_OVERFLOW                         \
            };                                                                 \
                                                                               \
            const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t   \
                config = make_config_##SUFFIX(&control);                      \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            reset_observation();                                               \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_NUMERICAL_FAILURE                            \
                || observation.reference_calls != 1U                          \
                || observation.environment_calls != 1U                        \
                || observation.coefficient_calls != 1U                        \
                || !result_is_exact_zero_##SUFFIX(&result))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_EDGE_MATRIX(
    float,
    float,
    FLT_TRUE_MIN,
    FLT_MAX,
    bbtc_eb_relative_air_float_t,
    bbtc_eb_relative_air_evaluate_float
)

BBTC_TEST_DEFINE_EDGE_MATRIX(
    double,
    double,
    DBL_TRUE_MIN,
    DBL_MAX,
    bbtc_eb_relative_air_double_t,
    bbtc_eb_relative_air_evaluate_double
)

BBTC_TEST_DEFINE_EDGE_MATRIX(
    long_double,
    long double,
    LDBL_TRUE_MIN,
    LDBL_MAX,
    bbtc_eb_relative_air_long_double_t,
    bbtc_eb_relative_air_evaluate_long_double
)

#undef BBTC_TEST_DEFINE_EDGE_MATRIX


/*****************************************************************************/
/* Audit-V2 explicit contract-gap coverage                                    */
/*****************************************************************************/

/**
 * @brief Define the additional EB3.5 contract proofs for one native family.
 *
 * These tests intentionally live beside, rather than inside, the existing
 * edge-case matrix. That keeps each proof narrow and avoids coupling unrelated
 * edge fixtures merely to satisfy audit coverage.
 */
#define BBTC_TEST_DEFINE_AUDIT_V2_EXTRA(SUFFIX, SCALAR, MAX_VALUE)             \
    static bbtc_status_e                                                       \
    audit_v2_axis_coefficient_provider_##SUFFIX(                               \
        const void* const context,                                             \
        const SCALAR mach_number,                                              \
        const bbtc_eb_aerodynamic_angles_##SUFFIX##_t* const angles,          \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t* const out_result \
    )                                                                          \
    {                                                                          \
        (void)context;                                                         \
        (void)mach_number;                                                     \
        (void)angles;                                                          \
                                                                               \
        /* Successful callbacks explicitly initialize the complete result. */ \
        *out_result =                                                          \
            (bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t){0};         \
                                                                               \
        out_result->coefficients.force_x_coefficient = (SCALAR)-0.5;          \
        out_result->coefficients.pitch_moment_coefficient = (SCALAR)2;        \
        out_result->applicability_flags =                                     \
            BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;                 \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    static bbtc_status_e                                                       \
    audit_v2_moment_overflow_provider_##SUFFIX(                                \
        const void* const context,                                             \
        const SCALAR mach_number,                                              \
        const bbtc_eb_aerodynamic_angles_##SUFFIX##_t* const angles,          \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t* const out_result \
    )                                                                          \
    {                                                                          \
        (void)context;                                                         \
        (void)mach_number;                                                     \
        (void)angles;                                                          \
                                                                               \
        *out_result =                                                          \
            (bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t){0};         \
        out_result->coefficients.pitch_moment_coefficient = (MAX_VALUE);      \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    static int                                                                 \
    test_audit_v2_contract_gaps_##SUFFIX(void)                                 \
    {                                                                          \
        /*                                                                     \
         * Zero relative-air speed is intentionally intercepted before EB3.2. \
         * Prove independently that the same exact zero vector remains outside \
         * EB3.2's mathematical angle domain.                                  \
         */                                                                    \
        {                                                                      \
            const bbtc_eb_vec3_##SUFFIX##_t zero_flow = {0};                  \
            bbtc_eb_aerodynamic_angles_##SUFFIX##_t angles = {0};            \
                                                                               \
            if (bbtc_eb_aerodynamic_angles_evaluate_##SUFFIX(                 \
                    &zero_flow,                                                \
                    &angles                                                    \
                ) != BBTC_STATUS_OUTSIDE_DOMAIN)                              \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Reconstruct the accepted positive-density/positive-speed q-underflow\
         * fixture and ask EB3.4 directly to prove exact-positive-zero load.   \
         */                                                                    \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_DYNAMIC_PRESSURE_UNDERFLOW                   \
            };                                                                 \
                                                                               \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_environment_sample_##SUFFIX##_t environment = {0};       \
                                                                               \
            if (test_environment_provider_##SUFFIX(                            \
                    &control,                                                  \
                    &state.position_m,                                         \
                    state.time_s,                                              \
                    &environment                                               \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            bbtc_eb_relative_air_##SUFFIX##_t relative_air = {0};            \
                                                                               \
            if (bbtc_eb_relative_air_evaluate_##SUFFIX(                       \
                    &state.velocity_m_per_s,                                   \
                    &environment,                                              \
                    &relative_air                                              \
                ) != BBTC_STATUS_SUCCESS                                      \
                || !(environment.air_density_kg_per_m3 > (SCALAR)0)          \
                || !(relative_air.projectile_relative_to_air_speed_m_per_s    \
                    > (SCALAR)0)                                              \
                || relative_air.dynamic_pressure_pa != (SCALAR)0)             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const bbtc_eb_aerodynamic_coefficients_##SUFFIX##_t coefficients =\
            {                                                                  \
                .force_x_coefficient = (SCALAR)-0.5                           \
            };                                                                 \
                                                                               \
            bbtc_eb_force_moment_##SUFFIX##_t load = {0};                    \
                                                                               \
            if (bbtc_eb_aerodynamic_force_moment_evaluate_##SUFFIX(           \
                    relative_air.dynamic_pressure_pa,                          \
                    (SCALAR)1,                                                 \
                    (SCALAR)1,                                                 \
                    &state.orientation_world_from_body,                        \
                    &coefficients,                                             \
                    &load                                                      \
                ) != BBTC_STATUS_SUCCESS                                      \
                || load.applied_force_reference_n.x != (SCALAR)0             \
                || load.applied_force_reference_n.y != (SCALAR)0             \
                || load.applied_force_reference_n.z != (SCALAR)0             \
                || load.applied_moment_body_n_m.x != (SCALAR)0               \
                || load.applied_moment_body_n_m.y != (SCALAR)0               \
                || load.applied_moment_body_n_m.z != (SCALAR)0               \
                || signbit(load.applied_force_reference_n.x)                  \
                || signbit(load.applied_force_reference_n.y)                  \
                || signbit(load.applied_force_reference_n.z)                  \
                || signbit(load.applied_moment_body_n_m.x)                    \
                || signbit(load.applied_moment_body_n_m.y)                    \
                || signbit(load.applied_moment_body_n_m.z))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Constant and aerodynamic B8 loads must compose componentwise in    \
         * their already-frozen axes.                                          \
         *                                                                     \
         * q=.5, C_X=-.5 -> aero F_ref.x=-.25 N.                              \
         * q=.5, C_m=2, S=d=1 -> aero M_body.y=+1 N*m.                        \
         * Constant +2 X N and +2 Y N*m therefore yield +1.75 m/s^2 and      \
         * +3 rad/s^2 for the unit mass/inertia fixture.                       \
         */                                                                    \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_ORDINARY                                     \
            };                                                                 \
                                                                               \
            bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t config =\
                make_config_##SUFFIX(&control);                                \
                                                                               \
            config.aerodynamic_coefficient_provider.evaluate =                \
                audit_v2_axis_coefficient_provider_##SUFFIX;                  \
            config.aerodynamic_coefficient_provider.context = NULL;           \
            config.constant_force_moment.applied_force_reference_n.x =        \
                (SCALAR)2;                                                     \
            config.constant_force_moment.applied_moment_body_n_m.y =          \
                (SCALAR)2;                                                     \
                                                                               \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_SUCCESS                                      \
                || result.derivative.velocity_derivative_reference_m_per_s2.x \
                    != (SCALAR)1.75                                           \
                || result.derivative.angular_velocity_derivative_body_rad_per_s2.y \
                    != (SCALAR)3                                              \
                || result.applicability_flags                                 \
                    != BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED)      \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * A pi active rotation about body/world +Z maps body +X to reference \
         * -X exactly. A body-X force of -.25 N therefore becomes reference   \
         * +.25 N. Pitch moment remains in canonical body Y.                   \
         */                                                                    \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_ORDINARY                                     \
            };                                                                 \
                                                                               \
            bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t config =\
                make_config_##SUFFIX(&control);                                \
            config.aerodynamic_coefficient_provider.evaluate =                \
                audit_v2_axis_coefficient_provider_##SUFFIX;                  \
            config.aerodynamic_coefficient_provider.context = NULL;           \
                                                                               \
            bbtc_eb_rigid_body_state_##SUFFIX##_t state =                     \
                make_state_##SUFFIX(&control);                                 \
            state.orientation_world_from_body.x = (SCALAR)0;                  \
            state.orientation_world_from_body.y = (SCALAR)0;                  \
            state.orientation_world_from_body.z = (SCALAR)1;                  \
            state.orientation_world_from_body.w = (SCALAR)0;                  \
                                                                               \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_SUCCESS                                      \
                || result.derivative.velocity_derivative_reference_m_per_s2.x \
                    != (SCALAR)0.25                                           \
                || result.derivative.angular_velocity_derivative_body_rad_per_s2.y \
                    != (SCALAR)1                                              \
                || result.applicability_flags                                 \
                    != BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED)      \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Moment composition gets the same overflow treatment as force.      \
         * With q=.5 and C_m=MAX, aerodynamic M_y is finite and positive.      \
         * Adding an independently valid constant MAX body-Y moment must       \
         * overflow during B8 composition and fail transactionally.            \
         */                                                                    \
        {                                                                      \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_ORDINARY                                     \
            };                                                                 \
                                                                               \
            bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t config =\
                make_config_##SUFFIX(&control);                                \
            config.aerodynamic_coefficient_provider.evaluate =                \
                audit_v2_moment_overflow_provider_##SUFFIX;                   \
            config.aerodynamic_coefficient_provider.context = NULL;           \
            config.constant_force_moment.applied_moment_body_n_m.y =          \
                (MAX_VALUE);                                                   \
                                                                               \
            const bbtc_eb_rigid_body_state_##SUFFIX##_t state =               \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};   \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &state,                                                    \
                    &result                                                    \
                ) != BBTC_STATUS_NUMERICAL_FAILURE                            \
                || !result_is_exact_zero_##SUFFIX(&result))                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Prove caller-owned model/config/state object representations remain \
         * unchanged and that repeated B10 evaluation introduces no hidden    \
         * applicability accumulator.                                          \
         */                                                                    \
        {                                                                      \
            bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t model =              \
            {                                                                  \
                .zero_incidence_axial_force_coefficient = (SCALAR)-0.5,       \
                .backward_minus_forward_axial_force_coefficient = (SCALAR)0,  \
                .transverse_force_slope_per_rad = (SCALAR)0,                  \
                .transverse_moment_slope_per_rad = (SCALAR)0,                 \
                .minimum_calibrated_mach = (SCALAR)0,                         \
                .maximum_calibrated_mach = (SCALAR)0.5,                       \
                .maximum_calibrated_incidence_rad = (SCALAR)1                \
            };                                                                 \
                                                                               \
            bbtc_eb_aerodynamic_coefficient_provider_##SUFFIX##_t             \
                coefficient_provider = {0};                                    \
                                                                               \
            if (bbtc_eb_basic_aerodynamic_model_provider_bind_##SUFFIX(       \
                    &model,                                                    \
                    &coefficient_provider                                      \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const test_control_t control =                                    \
            {                                                                  \
                .mode = TEST_MODE_ORDINARY                                     \
            };                                                                 \
                                                                               \
            bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t config =\
                make_config_##SUFFIX(&control);                                \
            config.aerodynamic_coefficient_provider = coefficient_provider;    \
                                                                               \
            bbtc_eb_rigid_body_state_##SUFFIX##_t outside_state =             \
                make_state_##SUFFIX(&control);                                 \
            bbtc_eb_rigid_body_state_##SUFFIX##_t inside_state =              \
                outside_state;                                                 \
            inside_state.velocity_m_per_s.x = (SCALAR)0.25;                   \
                                                                               \
            unsigned char model_before[sizeof(model)];                         \
            unsigned char config_before[sizeof(config)];                       \
            unsigned char outside_before[sizeof(outside_state)];               \
            unsigned char inside_before[sizeof(inside_state)];                 \
                                                                               \
            memcpy(model_before, &model, sizeof(model));                       \
            memcpy(config_before, &config, sizeof(config));                    \
            memcpy(outside_before, &outside_state, sizeof(outside_state));     \
            memcpy(inside_before, &inside_state, sizeof(inside_state));        \
                                                                               \
            bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t direct = {0};   \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &outside_state,                                            \
                    &direct                                                    \
                ) != BBTC_STATUS_SUCCESS                                      \
                || direct.applicability_flags                                 \
                    != BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN)         \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            bbtc_eb_state_derivative_provider_##SUFFIX##_t provider = {0};    \
                                                                               \
            if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(          \
                    &config,                                                   \
                    &provider                                                  \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            unsigned char provider_before[sizeof(provider)];                   \
            memcpy(provider_before, &provider, sizeof(provider));              \
                                                                               \
            bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t first = {0};    \
            bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t second = {0};   \
                                                                               \
            if (bbtc_eb_state_derivative_provider_evaluate_##SUFFIX(          \
                    &provider,                                                 \
                    &outside_state,                                            \
                    &first                                                     \
                ) != BBTC_STATUS_SUCCESS                                      \
                || bbtc_eb_state_derivative_provider_evaluate_##SUFFIX(       \
                    &provider,                                                 \
                    &outside_state,                                            \
                    &second                                                    \
                ) != BBTC_STATUS_SUCCESS                                      \
                || !derivative_equal_##SUFFIX(&first, &second)                \
                || memcmp(                                                     \
                    provider_before,                                           \
                    &provider,                                                 \
                    sizeof(provider)                                           \
                ) != 0)                                                        \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * If B10 secretly accumulated the outside-calibration flag, a    \
             * subsequent inside-domain direct result could expose stateful    \
             * contamination. It must report only the current evaluation.      \
             */                                                                \
            if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(               \
                    &config,                                                   \
                    &inside_state,                                             \
                    &direct                                                    \
                ) != BBTC_STATUS_SUCCESS                                      \
                || direct.applicability_flags                                 \
                    != BBTC_APPLICABILITY_NONE_REPORTED)                      \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            if (memcmp(model_before, &model, sizeof(model)) != 0              \
                || memcmp(config_before, &config, sizeof(config)) != 0        \
                || memcmp(                                                     \
                    outside_before,                                            \
                    &outside_state,                                            \
                    sizeof(outside_state)                                      \
                ) != 0                                                         \
                || memcmp(                                                     \
                    inside_before,                                             \
                    &inside_state,                                             \
                    sizeof(inside_state)                                       \
                ) != 0)                                                        \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_AUDIT_V2_EXTRA(float, float, FLT_MAX)
BBTC_TEST_DEFINE_AUDIT_V2_EXTRA(double, double, DBL_MAX)
BBTC_TEST_DEFINE_AUDIT_V2_EXTRA(long_double, long double, LDBL_MAX)

#undef BBTC_TEST_DEFINE_AUDIT_V2_EXTRA


/*****************************************************************************/
/* Test entry point                                                           */
/*****************************************************************************/

int
main(void)
{
    if (test_configuration_and_binding_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_configuration_and_binding_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_configuration_and_binding_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_entry_validation_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_entry_validation_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_entry_validation_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_ordinary_pipeline_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_ordinary_pipeline_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_ordinary_pipeline_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_edge_matrix_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_edge_matrix_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_edge_matrix_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_audit_v2_contract_gaps_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_audit_v2_contract_gaps_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_audit_v2_contract_gaps_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
