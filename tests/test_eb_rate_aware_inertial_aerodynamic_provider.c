/**
 * @file
 * @brief Adversarial tests for EB4.5 rate-aware inertial composition.
 *
 * The suite verifies the public ABI surface, provider sequencing, structural
 * zero paths, the unsupported pure-rotation zero-speed boundary, rate
 * derivation, applicability propagation, fail-closed behavior, B10 delegation,
 * numerical failures, and the intended EB3+EB4.3+EB4.4 composition chain.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


#define BBTC_TEST_DEFINE_SIGNATURE_CHECKS(SUFFIX)                                                            \
    typedef bbtc_status_e                                                                                    \
    (*config_validate_##SUFFIX##_fn)(                                                                        \
        const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t*                          \
    );                                                                                                       \
                                                                                                             \
    typedef bbtc_status_e                                                                                    \
    (*evaluate_##SUFFIX##_fn)(                                                                               \
        const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t*,                         \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t*,                                                        \
        bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t*                                         \
    );                                                                                                       \
                                                                                                             \
    typedef bbtc_status_e                                                                                    \
    (*bind_##SUFFIX##_fn)(                                                                                   \
        const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t*,                         \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t*                                                      \
    );                                                                                                       \
                                                                                                             \
    static_assert(                                                                                           \
        _Generic(                                                                                            \
            &bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX,                      \
            config_validate_##SUFFIX##_fn: 1,                                                                \
            default: 0                                                                                       \
        )                                                                                                    \
    );                                                                                                       \
                                                                                                             \
    static_assert(                                                                                           \
        _Generic(                                                                                            \
            &bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX,                                      \
            evaluate_##SUFFIX##_fn: 1,                                                                       \
            default: 0                                                                                       \
        )                                                                                                    \
    );                                                                                                       \
                                                                                                             \
    static_assert(                                                                                           \
        _Generic(                                                                                            \
            &bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX,                                 \
            bind_##SUFFIX##_fn: 1,                                                                           \
            default: 0                                                                                       \
        )                                                                                                    \
    );                                                                                                       \
                                                                                                             \
    static_assert(                                                                                           \
        offsetof(                                                                                            \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t,                            \
            projectile                                                                                       \
        )                                                                                                    \
        < offsetof(                                                                                          \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t,                            \
            constant_force_moment                                                                            \
        )                                                                                                    \
    );                                                                                                       \
                                                                                                             \
    static_assert(                                                                                           \
        offsetof(                                                                                            \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t,                            \
            constant_force_moment                                                                            \
        )                                                                                                    \
        < offsetof(                                                                                          \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t,                            \
            reference_frame_provider                                                                         \
        )                                                                                                    \
    );                                                                                                       \
                                                                                                             \
    static_assert(                                                                                           \
        offsetof(                                                                                            \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t,                            \
            reference_frame_provider                                                                         \
        )                                                                                                    \
        < offsetof(                                                                                          \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t,                            \
            environment_provider                                                                             \
        )                                                                                                    \
    );                                                                                                       \
                                                                                                             \
    static_assert(                                                                                           \
        offsetof(                                                                                            \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t,                            \
            environment_provider                                                                             \
        )                                                                                                    \
        < offsetof(                                                                                          \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t,                            \
            body_rate_aerodynamic_coefficient_provider                                                       \
        )                                                                                                    \
    );                                                                                                       \
                                                                                                             \
    static_assert(                                                                                           \
        offsetof(                                                                                            \
            bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t,                                     \
            derivative                                                                                       \
        )                                                                                                    \
        < offsetof(                                                                                          \
            bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t,                                     \
            applicability_flags                                                                              \
        )                                                                                                    \
    );


BBTC_TEST_DEFINE_SIGNATURE_CHECKS(float)
BBTC_TEST_DEFINE_SIGNATURE_CHECKS(double)
BBTC_TEST_DEFINE_SIGNATURE_CHECKS(long_double)

#undef BBTC_TEST_DEFINE_SIGNATURE_CHECKS


typedef enum test_mode_e
{
    TEST_MODE_ORDINARY = 0,
    TEST_MODE_REFERENCE_FAILURE,
    TEST_MODE_NONINERTIAL_REFERENCE,
    TEST_MODE_ENVIRONMENT_FAILURE,
    TEST_MODE_COEFFICIENT_FAILURE,
    TEST_MODE_ZERO_SPEED_ZERO_ROTATION,
    TEST_MODE_ZERO_SPEED_ROTATING,
    TEST_MODE_VACUUM_ROTATING,
    TEST_MODE_PURE_LATERAL,
    TEST_MODE_DYNAMIC_PRESSURE_UNDERFLOW,
    TEST_MODE_RELATIVE_AIR_OVERFLOW,
    TEST_MODE_BODY_RATE_FAILURE,
    TEST_MODE_COMPOSITION_OVERFLOW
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
    long double spin_rate_parameter;
    long double pitch_rate_parameter;
    long double yaw_rate_parameter;
}
test_observation_t;


static test_observation_t observation = {0};


static void
reset_observation(void)
{
    observation = (test_observation_t){0};
}


#define BBTC_TEST_DEFINE_PROVIDERS(SUFFIX, SCALAR, TRUE_MIN, MAX_VALUE)                                      \
    static bbtc_status_e                                                                                     \
    test_reference_provider_##SUFFIX(                                                                        \
        const void* const context,                                                                           \
        const bbtc_eb_vec3_##SUFFIX##_t* const position,                                                     \
        const SCALAR time_s,                                                                                 \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t* const out_sample                                        \
    )                                                                                                        \
    {                                                                                                        \
        (void)position;                                                                                      \
        (void)time_s;                                                                                        \
        const test_control_t* const control = context;                                                       \
        ++observation.reference_calls;                                                                       \
        observation.reference_order = ++observation.sequence;                                                \
                                                                                                             \
        if (control == NULL)                                                                                 \
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                                                   \
                                                                                                             \
        *out_sample = (bbtc_eb_reference_frame_sample_##SUFFIX##_t){0};                                      \
                                                                                                             \
        if (control->mode == TEST_MODE_REFERENCE_FAILURE)                                                    \
            return BBTC_STATUS_ITERATION_LIMIT;                                                              \
                                                                                                             \
        if (control->mode == TEST_MODE_NONINERTIAL_REFERENCE)                                                \
        {                                                                                                    \
            out_sample->reference_frame_angular_velocity_reference_rad_per_s.x =                             \
                (SCALAR)1;                                                                                   \
        }                                                                                                    \
                                                                                                             \
        if (control->mode == TEST_MODE_ZERO_SPEED_ZERO_ROTATION)                                             \
        {                                                                                                    \
            out_sample->gravitational_acceleration_reference_m_per_s2.x =                                    \
                (SCALAR)3;                                                                                   \
        }                                                                                                    \
                                                                                                             \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static bbtc_status_e                                                                                     \
    test_environment_provider_##SUFFIX(                                                                      \
        const void* const context,                                                                           \
        const bbtc_eb_vec3_##SUFFIX##_t* const position,                                                     \
        const SCALAR time_s,                                                                                 \
        bbtc_eb_environment_sample_##SUFFIX##_t* const out_sample                                            \
    )                                                                                                        \
    {                                                                                                        \
        (void)position;                                                                                      \
        (void)time_s;                                                                                        \
        const test_control_t* const control = context;                                                       \
        ++observation.environment_calls;                                                                     \
        observation.environment_order = ++observation.sequence;                                              \
                                                                                                             \
        if (control == NULL)                                                                                 \
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                                                   \
                                                                                                             \
        *out_sample = (bbtc_eb_environment_sample_##SUFFIX##_t){0};                                          \
                                                                                                             \
        if (control->mode == TEST_MODE_ENVIRONMENT_FAILURE)                                                  \
            return BBTC_STATUS_ITERATION_LIMIT;                                                              \
                                                                                                             \
        out_sample->temperature_k = (SCALAR)300;                                                             \
        out_sample->absolute_pressure_pa = (SCALAR)0;                                                        \
        out_sample->air_density_kg_per_m3 = (SCALAR)1;                                                       \
        out_sample->speed_of_sound_m_per_s = (SCALAR)1;                                                      \
                                                                                                             \
        if (control->mode == TEST_MODE_ZERO_SPEED_ZERO_ROTATION                                              \
            || control->mode == TEST_MODE_ZERO_SPEED_ROTATING)                                               \
        {                                                                                                    \
            out_sample->air_velocity_world_m_per_s.x = (SCALAR)1;                                            \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_VACUUM_ROTATING)                                                 \
        {                                                                                                    \
            out_sample->air_density_kg_per_m3 = (SCALAR)0;                                                   \
            out_sample->speed_of_sound_m_per_s = (SCALAR)0;                                                  \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_DYNAMIC_PRESSURE_UNDERFLOW)                                      \
        {                                                                                                    \
            out_sample->air_density_kg_per_m3 = (TRUE_MIN);                                                  \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_RELATIVE_AIR_OVERFLOW)                                           \
        {                                                                                                    \
            out_sample->air_velocity_world_m_per_s.x = -(MAX_VALUE);                                         \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_COMPOSITION_OVERFLOW)                                            \
        {                                                                                                    \
            out_sample->air_density_kg_per_m3 = (SCALAR)2;                                                   \
        }                                                                                                    \
                                                                                                             \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static bbtc_status_e                                                                                     \
    test_coefficient_provider_##SUFFIX(                                                                      \
        const void* const context,                                                                           \
        const SCALAR mach_number,                                                                            \
        const bbtc_eb_aerodynamic_angles_##SUFFIX##_t* const angles,                                         \
        const bbtc_eb_dimensionless_body_rates_##SUFFIX##_t* const rates,                                    \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t* const out_result                                \
    )                                                                                                        \
    {                                                                                                        \
        (void)mach_number;                                                                                   \
        (void)angles;                                                                                        \
        const test_control_t* const control = context;                                                       \
        ++observation.coefficient_calls;                                                                     \
        observation.coefficient_order = ++observation.sequence;                                              \
                                                                                                             \
        if (control == NULL || rates == NULL)                                                                \
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;                                                   \
                                                                                                             \
        observation.spin_rate_parameter = (long double)rates->spin_rate_parameter;                           \
        observation.pitch_rate_parameter = (long double)rates->pitch_rate_parameter;                         \
        observation.yaw_rate_parameter = (long double)rates->yaw_rate_parameter;                             \
        *out_result = (bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t){0};                              \
                                                                                                             \
        if (control->mode == TEST_MODE_COEFFICIENT_FAILURE)                                                  \
            return BBTC_STATUS_ITERATION_LIMIT;                                                              \
                                                                                                             \
        out_result->coefficients.force_x_coefficient =                                                       \
            control->mode == TEST_MODE_COMPOSITION_OVERFLOW                                                  \
                ? (MAX_VALUE)                                                                                \
                : (SCALAR)-0.5;                                                                              \
        out_result->coefficients.roll_moment_coefficient = (SCALAR)0.25;                                     \
        out_result->applicability_flags =                                                                    \
            BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;                                                \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }


BBTC_TEST_DEFINE_PROVIDERS(float, float, FLT_TRUE_MIN, FLT_MAX)
BBTC_TEST_DEFINE_PROVIDERS(double, double, DBL_TRUE_MIN, DBL_MAX)
BBTC_TEST_DEFINE_PROVIDERS(long_double, long double, LDBL_TRUE_MIN, LDBL_MAX)

#undef BBTC_TEST_DEFINE_PROVIDERS


#define BBTC_TEST_DEFINE_FIXTURES(SUFFIX, SCALAR, TRUE_MIN, MAX_VALUE)                                       \
    static bbtc_eb_rigid_body_state_##SUFFIX##_t                                                             \
    make_state_##SUFFIX(const test_control_t* const control)                                                 \
    {                                                                                                        \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state = {0};                                                   \
        state.orientation_world_from_body.w = (SCALAR)1;                                                     \
        state.velocity_m_per_s.x = (SCALAR)1;                                                                \
        state.angular_velocity_body_rad_per_s.x = (SCALAR)1;                                                 \
        state.angular_velocity_body_rad_per_s.y = (SCALAR)-2;                                                \
        state.angular_velocity_body_rad_per_s.z = (SCALAR)0.5;                                               \
                                                                                                             \
        if (control->mode == TEST_MODE_ZERO_SPEED_ZERO_ROTATION)                                             \
        {                                                                                                    \
            state.angular_velocity_body_rad_per_s = (bbtc_eb_vec3_##SUFFIX##_t){0};                          \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_ZERO_SPEED_ROTATING                                              \
            || control->mode == TEST_MODE_VACUUM_ROTATING)                                                   \
        {                                                                                                    \
            state.angular_velocity_body_rad_per_s =                                                          \
                (bbtc_eb_vec3_##SUFFIX##_t){.x = (SCALAR)1};                                                 \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_PURE_LATERAL)                                                    \
        {                                                                                                    \
            state.velocity_m_per_s.x = (SCALAR)0;                                                            \
            state.velocity_m_per_s.y = (SCALAR)1;                                                            \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_RELATIVE_AIR_OVERFLOW)                                           \
        {                                                                                                    \
            state.velocity_m_per_s.x = (MAX_VALUE);                                                          \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_BODY_RATE_FAILURE)                                               \
        {                                                                                                    \
            state.velocity_m_per_s.x = (TRUE_MIN);                                                           \
            state.angular_velocity_body_rad_per_s.x = (MAX_VALUE);                                           \
            state.angular_velocity_body_rad_per_s.y = (SCALAR)0;                                             \
            state.angular_velocity_body_rad_per_s.z = (SCALAR)0;                                             \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_COMPOSITION_OVERFLOW)                                            \
        {                                                                                                    \
            state.angular_velocity_body_rad_per_s = (bbtc_eb_vec3_##SUFFIX##_t){0};                          \
        }                                                                                                    \
                                                                                                             \
        return state;                                                                                        \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static bbtc_eb_projectile_properties_##SUFFIX##_t make_projectile_##SUFFIX(void)                         \
    {                                                                                                        \
        return (bbtc_eb_projectile_properties_##SUFFIX##_t)                                                  \
        {                                                                                                    \
            .principal_inertia =                                                                             \
            {                                                                                                \
                .moment_about_x_kg_m2 = (SCALAR)1,                                                           \
                .moment_about_y_kg_m2 = (SCALAR)1,                                                           \
                .moment_about_z_kg_m2 = (SCALAR)1                                                            \
            },                                                                                               \
            .mass_kg = (SCALAR)1,                                                                            \
            .reference_diameter_m = (SCALAR)1,                                                               \
            .reference_area_m2 = (SCALAR)1                                                                   \
        };                                                                                                   \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t                              \
    make_config_##SUFFIX(const test_control_t* const control)                                                \
    {                                                                                                        \
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t config = {0};                   \
        config.projectile = make_projectile_##SUFFIX();                                                      \
        config.reference_frame_provider.sample = test_reference_provider_##SUFFIX;                           \
        config.reference_frame_provider.context = control;                                                   \
        config.environment_provider.sample = test_environment_provider_##SUFFIX;                             \
        config.environment_provider.context = control;                                                       \
        config.body_rate_aerodynamic_coefficient_provider.evaluate =                                         \
            test_coefficient_provider_##SUFFIX;                                                              \
        config.body_rate_aerodynamic_coefficient_provider.context = control;                                 \
                                                                                                             \
        if (control->mode == TEST_MODE_ZERO_SPEED_ZERO_ROTATION)                                             \
        {                                                                                                    \
            config.constant_force_moment.applied_force_reference_n.x = (SCALAR)2;                            \
        }                                                                                                    \
        else if (control->mode == TEST_MODE_COMPOSITION_OVERFLOW)                                            \
        {                                                                                                    \
            config.constant_force_moment.applied_force_reference_n.x = (MAX_VALUE);                          \
        }                                                                                                    \
                                                                                                             \
        return config;                                                                                       \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int result_is_zero_##SUFFIX(                                                                      \
        const bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t* const result                      \
    )                                                                                                        \
    {                                                                                                        \
        const bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const d = &result->derivative;               \
        return d->orientation_world_from_body_derivative_per_s.x == (SCALAR)0                                \
            && d->orientation_world_from_body_derivative_per_s.y == (SCALAR)0                                \
            && d->orientation_world_from_body_derivative_per_s.z == (SCALAR)0                                \
            && d->orientation_world_from_body_derivative_per_s.w == (SCALAR)0                                \
            && d->position_derivative_reference_m_per_s.x == (SCALAR)0                                       \
            && d->position_derivative_reference_m_per_s.y == (SCALAR)0                                       \
            && d->position_derivative_reference_m_per_s.z == (SCALAR)0                                       \
            && d->velocity_derivative_reference_m_per_s2.x == (SCALAR)0                                      \
            && d->velocity_derivative_reference_m_per_s2.y == (SCALAR)0                                      \
            && d->velocity_derivative_reference_m_per_s2.z == (SCALAR)0                                      \
            && d->angular_velocity_derivative_body_rad_per_s2.x == (SCALAR)0                                 \
            && d->angular_velocity_derivative_body_rad_per_s2.y == (SCALAR)0                                 \
            && d->angular_velocity_derivative_body_rad_per_s2.z == (SCALAR)0                                 \
            && result->applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED;                              \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int derivative_equal_##SUFFIX(                                                                    \
        const bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const a,                                     \
        const bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const b                                      \
    )                                                                                                        \
    {                                                                                                        \
        return a->orientation_world_from_body_derivative_per_s.x                                             \
                == b->orientation_world_from_body_derivative_per_s.x                                         \
            && a->orientation_world_from_body_derivative_per_s.y                                             \
                == b->orientation_world_from_body_derivative_per_s.y                                         \
            && a->orientation_world_from_body_derivative_per_s.z                                             \
                == b->orientation_world_from_body_derivative_per_s.z                                         \
            && a->orientation_world_from_body_derivative_per_s.w                                             \
                == b->orientation_world_from_body_derivative_per_s.w                                         \
            && a->position_derivative_reference_m_per_s.x                                                    \
                == b->position_derivative_reference_m_per_s.x                                                \
            && a->position_derivative_reference_m_per_s.y                                                    \
                == b->position_derivative_reference_m_per_s.y                                                \
            && a->position_derivative_reference_m_per_s.z                                                    \
                == b->position_derivative_reference_m_per_s.z                                                \
            && a->velocity_derivative_reference_m_per_s2.x                                                   \
                == b->velocity_derivative_reference_m_per_s2.x                                               \
            && a->velocity_derivative_reference_m_per_s2.y                                                   \
                == b->velocity_derivative_reference_m_per_s2.y                                               \
            && a->velocity_derivative_reference_m_per_s2.z                                                   \
                == b->velocity_derivative_reference_m_per_s2.z                                               \
            && a->angular_velocity_derivative_body_rad_per_s2.x                                              \
                == b->angular_velocity_derivative_body_rad_per_s2.x                                          \
            && a->angular_velocity_derivative_body_rad_per_s2.y                                              \
                == b->angular_velocity_derivative_body_rad_per_s2.y                                          \
            && a->angular_velocity_derivative_body_rad_per_s2.z                                              \
                == b->angular_velocity_derivative_body_rad_per_s2.z;                                         \
    }


BBTC_TEST_DEFINE_FIXTURES(float, float, FLT_TRUE_MIN, FLT_MAX)
BBTC_TEST_DEFINE_FIXTURES(double, double, DBL_TRUE_MIN, DBL_MAX)
BBTC_TEST_DEFINE_FIXTURES(long_double, long double, LDBL_TRUE_MIN, LDBL_MAX)

#undef BBTC_TEST_DEFINE_FIXTURES


#define BBTC_TEST_DEFINE_FAMILY_TESTS(SUFFIX, SCALAR)                                                        \
    static int test_family_##SUFFIX(void)                                                                    \
    {                                                                                                        \
        test_control_t control = {.mode = TEST_MODE_ORDINARY};                                               \
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t config =                        \
            make_config_##SUFFIX(&control);                                                                  \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state = make_state_##SUFFIX(&control);                         \
        bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t result = {0};                            \
                                                                                                             \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                       \
                &config                                                                                      \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || observation.sequence != 0U)                                                                   \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t invalid = config;               \
        invalid.projectile.mass_kg = (SCALAR)0;                                                              \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                       \
                &invalid                                                                                     \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN)                                                                 \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        invalid = config;                                                                                    \
        invalid.constant_force_moment.applied_force_reference_n.x = (SCALAR)NAN;                             \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                       \
                &invalid                                                                                     \
            ) != BBTC_STATUS_NAN_INPUT)                                                                      \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        invalid = config;                                                                                    \
        invalid.reference_frame_provider.sample = NULL;                                                      \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                       \
                &invalid                                                                                     \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        invalid = config;                                                                                    \
        invalid.environment_provider.sample = NULL;                                                          \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                       \
                &invalid                                                                                     \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        invalid = config;                                                                                    \
        invalid.body_rate_aerodynamic_coefficient_provider.evaluate = NULL;                                  \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                       \
                &invalid                                                                                     \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                                                \
            || observation.sequence != 0U)                                                                   \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t binding_provider = {0};                               \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                                  \
                &config, &binding_provider                                                                   \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || binding_provider.evaluate == NULL                                                             \
            || binding_provider.context != &config)                                                          \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                                  \
                NULL, &binding_provider                                                                      \
            ) != BBTC_STATUS_INVALID_ARGUMENT                                                                \
            || binding_provider.evaluate != NULL                                                             \
            || binding_provider.context != NULL                                                              \
            || bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                               \
                &config, NULL                                                                                \
            ) != BBTC_STATUS_INVALID_ARGUMENT)                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t invalid_state = state;                                         \
        invalid_state.time_s = (SCALAR)-1;                                                                   \
        invalid = config;                                                                                    \
        invalid.environment_provider.sample = NULL;                                                          \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &invalid, &invalid_state, &result                                                            \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                                                                  \
            || !result_is_zero_##SUFFIX(&result))                                                            \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || observation.reference_order != 1U                                                             \
            || observation.environment_order != 2U                                                           \
            || observation.coefficient_order != 3U                                                           \
            || observation.spin_rate_parameter != 0.5L                                                       \
            || observation.pitch_rate_parameter != -1.0L                                                     \
            || observation.yaw_rate_parameter != 0.25L                                                       \
            || result.derivative.velocity_derivative_reference_m_per_s2.x != (SCALAR)-0.25                   \
            || result.derivative.angular_velocity_derivative_body_rad_per_s2.x != (SCALAR)0.125              \
            || result.applicability_flags                                                                    \
                != BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED)                                         \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_NONINERTIAL_REFERENCE;                                                      \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                                                     \
            || observation.environment_calls != 0U                                                           \
            || observation.coefficient_calls != 0U)                                                          \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_REFERENCE_FAILURE;                                                          \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_ITERATION_LIMIT                                                                 \
            || observation.environment_calls != 0U)                                                          \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_ENVIRONMENT_FAILURE;                                                        \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_ITERATION_LIMIT                                                                 \
            || observation.coefficient_calls != 0U)                                                          \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_VACUUM_ROTATING;                                                            \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || observation.coefficient_calls != 0U                                                           \
            || result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED)                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_ZERO_SPEED_ZERO_ROTATION;                                                   \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || observation.coefficient_calls != 0U                                                           \
            || result.derivative.velocity_derivative_reference_m_per_s2.x != (SCALAR)5                       \
            || result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED)                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_ZERO_SPEED_ROTATING;                                                        \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                                                     \
            || observation.coefficient_calls != 0U                                                           \
            || !result_is_zero_##SUFFIX(&result))                                                            \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t provider = {0};                                       \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                                  \
                &config, &provider                                                                           \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t derivative = {0};                                   \
        if (bbtc_eb_state_derivative_provider_evaluate_##SUFFIX(                                             \
                &provider, &state, &derivative                                                               \
            ) != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION)                                                    \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_DYNAMIC_PRESSURE_UNDERFLOW;                                                 \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || observation.coefficient_calls != 1U                                                           \
            || result.applicability_flags                                                                    \
                != BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED)                                         \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_PURE_LATERAL;                                                               \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_OUTSIDE_DOMAIN                                                                  \
            || observation.coefficient_calls != 0U                                                           \
            || !result_is_zero_##SUFFIX(&result))                                                            \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_BODY_RATE_FAILURE;                                                          \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_NUMERICAL_FAILURE                                                               \
            || observation.coefficient_calls != 0U                                                           \
            || !result_is_zero_##SUFFIX(&result))                                                            \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_COEFFICIENT_FAILURE;                                                        \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_ITERATION_LIMIT                                                                 \
            || observation.coefficient_calls != 1U                                                           \
            || !result_is_zero_##SUFFIX(&result))                                                            \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_RELATIVE_AIR_OVERFLOW;                                                      \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_NUMERICAL_FAILURE                                                               \
            || observation.coefficient_calls != 0U)                                                          \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_COMPOSITION_OVERFLOW;                                                       \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        reset_observation();                                                                                 \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_NUMERICAL_FAILURE                                                               \
            || observation.coefficient_calls != 1U                                                           \
            || !result_is_zero_##SUFFIX(&result))                                                            \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        control.mode = TEST_MODE_ORDINARY;                                                                   \
        config = make_config_##SUFFIX(&control);                                                             \
        state = make_state_##SUFFIX(&control);                                                               \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config, &state, &result                                                                     \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                               \
                &config, &provider                                                                           \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || bbtc_eb_state_derivative_provider_evaluate_##SUFFIX(                                          \
                &provider, &state, &derivative                                                               \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || !derivative_equal_##SUFFIX(&result.derivative, &derivative))                                  \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        return EXIT_SUCCESS;                                                                                 \
    }


BBTC_TEST_DEFINE_FAMILY_TESTS(float, float)
BBTC_TEST_DEFINE_FAMILY_TESTS(double, double)
BBTC_TEST_DEFINE_FAMILY_TESTS(long_double, long double)

#undef BBTC_TEST_DEFINE_FAMILY_TESTS


static int
test_real_composed_provider_double(void)
{
    const bbtc_eb_basic_aerodynamic_model_double_t basic_model =
    {
        .zero_incidence_axial_force_coefficient = -0.25,
        .backward_minus_forward_axial_force_coefficient = 0.5,
        .transverse_force_slope_per_rad = 1.0,
        .transverse_moment_slope_per_rad = -1.0,
        .minimum_calibrated_mach = 0.0,
        .maximum_calibrated_mach = 5.0,
        .maximum_calibrated_incidence_rad = 2.0
    };

    bbtc_eb_aerodynamic_coefficient_provider_double_t legacy_provider = {0};
    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &basic_model, &legacy_provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t
        static_provider = {0};
    if (bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_double(
            &legacy_provider, &static_provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_baseline_rotational_damping_model_double_t damping_model =
    {
        .roll_damping_derivative = -2.0,
        .pitch_damping_derivative = -3.0,
        .yaw_damping_derivative = -4.0,
        .minimum_calibrated_mach = 0.0,
        .maximum_calibrated_mach = 5.0,
        .maximum_calibrated_incidence_rad = 2.0,
        .maximum_calibrated_absolute_spin_rate_parameter = 2.0,
        .maximum_calibrated_absolute_pitch_rate_parameter = 2.0,
        .maximum_calibrated_absolute_yaw_rate_parameter = 2.0
    };

    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t
        damping_provider = {0};
    if (bbtc_eb_baseline_rotational_damping_model_provider_bind_double(
            &damping_model, &damping_provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t
        composition =
    {
        .first_provider = static_provider,
        .second_provider = damping_provider
    };

    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t
        composed_provider = {0};
    if (bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_double(
            &composition, &composed_provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const test_control_t control = {.mode = TEST_MODE_ORDINARY};
    bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_double_t config =
        {0};
    config.projectile = make_projectile_double();
    config.reference_frame_provider.sample = test_reference_provider_double;
    config.reference_frame_provider.context = &control;
    config.environment_provider.sample = test_environment_provider_double;
    config.environment_provider.context = &control;
    config.body_rate_aerodynamic_coefficient_provider = composed_provider;

    const bbtc_eb_rigid_body_state_double_t state = make_state_double(&control);
    bbtc_eb_rate_aware_inertial_aerodynamic_result_double_t result = {0};

    if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_double(
            &config, &state, &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result.derivative.velocity_derivative_reference_m_per_s2.x == -0.125
            && result.derivative.angular_velocity_derivative_body_rad_per_s2.x
                == -0.5
            && result.derivative.angular_velocity_derivative_body_rad_per_s2.y
                == 1.5
            && result.derivative.angular_velocity_derivative_body_rad_per_s2.z
                == -0.5
            && result.applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


int
main(void)
{
    if (test_family_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_family_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_family_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_real_composed_provider_double();
}
